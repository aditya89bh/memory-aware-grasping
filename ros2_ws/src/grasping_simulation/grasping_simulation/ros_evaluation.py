# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
"""
Evaluator tools for a running ROS 2 simulation: support removal and loads.

Ground-truth and world-changing access for **evaluation code only**
(tests, benchmarks). The simulation must be launched with an object and
``evaluator_tools:=true`` (simulation.launch.py), which makes the pedestal
a free body (scenes.SUPPORT_BODY) and loads mujoco_ros2_control's
ExternalWrenchPlugin. This module then:

- reads the object's pose from ``/evaluator/object_odometry``;
- removes the support by moving its free body away, and restores it, with
  ``/evaluator/set_free_joint_state`` (the headless evaluation instead
  disables the static pedestal's collisions; both leave the object held
  only by the fingers);
- places the object (pose, zero velocity) with the same service;
- applies a load to the object with ``/evaluator/apply_wrench`` and
  measures its displacement over the retention window;
- applies a load without blocking the simulator node (``SegmentedLoad``,
  04B C10): the ExternalWrenchPlugin answers only when a wrench expires and
  sleeps in its service callback until then, which stalls every other
  service of the simulator node, the gripper PID's parameter services
  included (04A, section E). A segmented load is a sequence of short
  wrenches, each requested when the previous one is answered, from a
  thread of its own; other requests wait at most one segment.

No application component may import this module or call these services
(grasping_control's test_observation_boundary); its measurements go only to
evaluator records (grasping_simulation.evaluation).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
import math
import threading
import time
import uuid

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Quaternion
from grasping_simulation import observations, scenes
from mujoco_ros2_control_msgs.msg import ExternalWrench, ExternalWrenchArray, FreeJointState
from mujoco_ros2_control_msgs.srv import ApplyExternalWrench, ResetWorld, SetFreeJointState
from nav_msgs.msg import Odometry
import numpy as np
from numpy.typing import NDArray
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.client import Client
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

OBJECT_BODY = 'object'
ODOMETRY_TOPIC = f'{observations.EVALUATOR_NAMESPACE}/object_odometry'
SET_FREE_JOINT_STATE = f'{observations.EVALUATOR_NAMESPACE}/set_free_joint_state'
APPLY_WRENCH = f'{observations.EVALUATOR_NAMESPACE}/apply_wrench'
RESET_WORLD = f'/{observations.SIMULATOR_NODE}/reset_world'
# Where the removed support is put: beside the gripper, on the floor
# (its centre at half its height), clear of the fingers and the object.
SUPPORT_PARKING_X = 0.3  # m
# The wrench outlasts the retention window by this much (see apply_load).
LOAD_MARGIN_S = 0.2
# A segmented load's wrench lengths (s): the longest wait it imposes on the
# simulator node's other services.
LOAD_SEGMENT_S = 0.05
MIN_LOAD_SEGMENT_S = 0.01
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]


@dataclass(frozen=True)
class ObjectSample:
    """One object pose from the simulator (ground truth)."""

    stamp: float  # s, simulation time
    position: NDArray[np.float64]  # m, world frame
    orientation: NDArray[np.float64]  # quaternion (w, x, y, z)


@dataclass(frozen=True)
class LoadMeasurement:
    """The object's displacement under a load, over the retention window."""

    displacement_m: float  # from the start of the load to the end of the window
    start: ObjectSample
    end: ObjectSample
    applied: bool  # the wrench service accepted the load


@dataclass(frozen=True)
class LoadSegment:
    """One wrench of a segmented load, in simulation time (s)."""

    requested: float  # the request was sent
    answered: float  # the plugin answered (the wrench has expired)
    duration_s: float  # the wrench's requested length
    applied: bool  # the plugin accepted it


@dataclass(frozen=True)
class SegmentedLoadRecord:
    """How a segmented load was applied: magnitude, direction, timing."""

    force_n: tuple[float, float, float]  # world frame, at the load's start
    window_s: float  # requested load duration, simulation time
    segment_s: float
    start: float  # simulation time of the first request
    segments: tuple[LoadSegment, ...]
    error: str  # empty when every segment was accepted and answered

    @property
    def covered_s(self) -> float:
        """Return the summed requested wrench time."""
        return sum(segment.duration_s for segment in self.segments if segment.applied)

    @property
    def gaps_s(self) -> tuple[float, ...]:
        """
        Return the time between each answer and the next request.

        An upper bound of the time with no wrench between two segments: the
        wrench ends when the plugin's sleep does (wall time) or earlier.
        """
        pairs = zip(self.segments, self.segments[1:], strict=False)
        return tuple(max(0.0, nxt.requested - prev.answered) for prev, nxt in pairs)

    @property
    def end(self) -> float:
        """Return the simulation time of the last answer."""
        return self.segments[-1].answered if self.segments else self.start

    @property
    def complete(self) -> bool:
        """Return whether the requested window was applied without error."""
        return not self.error and self.covered_s >= self.window_s - 1e-9

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-serialisable summary."""
        gaps = self.gaps_s
        return {
            'force_n': list(self.force_n),
            'window_s': self.window_s,
            'segment_s': self.segment_s,
            'start': self.start,
            'end': self.end,
            'segments': len(self.segments),
            'covered_s': self.covered_s,
            'max_gap_s': max(gaps, default=0.0),
            'total_gap_s': sum(gaps),
            'complete': self.complete,
            'error': self.error,
        }


def _rotate_into_body(
    force: NDArray[np.float64], wxyz: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Return the world-frame ``force`` in the frame of a body with ``wxyz``."""
    w, x, y, z = wxyz
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )
    return np.asarray(rotation.T @ force, dtype=np.float64)


class RosEvaluator:
    """
    Evaluator access to one simulated grasp scene.

    ``node`` must be spun by the caller's executor or with ``spin_once``;
    the blocking methods here spin it themselves when no executor runs it
    (``spin=True``, the default).
    """

    def __init__(self, node: Node, support_height: float, spin: bool = True) -> None:
        """Subscribe to the object odometry and create the service clients."""
        self._node = node
        self._spin = spin
        self._support_height = support_height
        self._lock = threading.Lock()
        self._samples: deque[ObjectSample] = deque(maxlen=20000)
        group = ReentrantCallbackGroup()
        node.create_subscription(
            Odometry,
            ODOMETRY_TOPIC,
            self._on_odometry,
            qos_profile_sensor_data,
            callback_group=group,
        )
        self._set_state = node.create_client(
            SetFreeJointState, SET_FREE_JOINT_STATE, callback_group=group
        )
        self._apply = node.create_client(ApplyExternalWrench, APPLY_WRENCH, callback_group=group)
        self._reset = node.create_client(ResetWorld, RESET_WORLD, callback_group=group)

    def _on_odometry(self, message: Odometry) -> None:
        pose = message.pose.pose
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        sample = ObjectSample(
            stamp,
            np.array([pose.position.x, pose.position.y, pose.position.z]),
            np.array(
                [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]
            ),
        )
        with self._lock:
            self._samples.append(sample)

    # -- waiting -------------------------------------------------------------

    def _wait(self, predicate: Callable[[], bool], timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            if self._spin:
                rclpy.spin_once(self._node, timeout_sec=0.02)
            else:
                time.sleep(0.01)
        return bool(predicate())

    def _call(self, client: Client, request: object, timeout: float) -> object:
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'evaluator service {client.srv_name} not available')
        future = client.call_async(request)
        if not self._wait(future.done, timeout):
            raise TimeoutError(f'no response from {client.srv_name}')
        result: object = future.result()  # type: ignore[no-untyped-call]
        return result

    def wait_ready(self, timeout: float = 30.0) -> None:
        """Wait for the odometry and both evaluator services."""
        if not self._wait(lambda: self.latest() is not None, timeout):
            raise TimeoutError(f'no {ODOMETRY_TOPIC} received')
        for client in (self._set_state, self._apply, self._reset):
            if not client.wait_for_service(timeout_sec=timeout):
                raise TimeoutError(f'evaluator service {client.srv_name} not available')

    # -- ground truth --------------------------------------------------------

    def latest(self) -> ObjectSample | None:
        """Return the most recent object pose, if any."""
        with self._lock:
            return self._samples[-1] if self._samples else None

    def sample_at(self, stamp: float) -> ObjectSample | None:
        """Return the last object pose at or before simulation time ``stamp``."""
        with self._lock:
            before = [sample for sample in self._samples if sample.stamp <= stamp]
        return before[-1] if before else None

    def samples_between(self, start: float, end: float) -> list[ObjectSample]:
        """Return the object poses with simulation time in ``[start, end]``."""
        with self._lock:
            return [sample for sample in self._samples if start <= sample.stamp <= end]

    def wait_until(self, stamp: float, timeout: float) -> ObjectSample:
        """Wait for an object pose at or after simulation time ``stamp``."""

        def reached() -> bool:
            sample = self.latest()
            return sample is not None and sample.stamp >= stamp

        if not self._wait(reached, timeout):
            raise TimeoutError(f'simulation time {stamp:.3f} s not reached')
        latest = self.latest()
        assert latest is not None
        return latest

    def settle(self, duration: float, timeout: float = 30.0) -> ObjectSample:
        """Wait ``duration`` seconds of simulation time; return the object pose."""
        start = self.latest()
        if start is None:
            raise RuntimeError('no object odometry yet')
        return self.wait_until(start.stamp + duration, timeout)

    # -- world changes -------------------------------------------------------

    @staticmethod
    def _free_body(
        body: str, position: tuple[float, float, float], wxyz: tuple[float, ...]
    ) -> FreeJointState:
        state = FreeJointState(name=body)
        x, y, z = (float(value) for value in position)
        state.pose.pose.position = Point(x=x, y=y, z=z)
        qw, qx, qy, qz = (float(value) for value in wxyz)
        state.pose.pose.orientation = Quaternion(w=qw, x=qx, y=qy, z=qz)
        return state

    def _set_free_body(
        self, body: str, position: tuple[float, float, float], wxyz: tuple[float, ...]
    ) -> None:
        state = self._free_body(body, position, wxyz)
        response = self._call(
            self._set_state, SetFreeJointState.Request(free_joints=[state]), timeout=10.0
        )
        assert isinstance(response, SetFreeJointState.Response)
        if not response.success:
            raise RuntimeError(f'set_free_joint_state({body}) failed: {response.message}')

    def reset(
        self,
        object_position: tuple[float, float, float] | None = None,
        object_wxyz: tuple[float, ...] = (1, 0, 0, 0),
    ) -> None:
        """
        Reset the world to its initial state; optionally place the object.

        mujoco_ros2_control's reset_world restores every joint (fingers,
        support, object) to the loaded scene's state at rest, resets the
        hardware PIDs and keeps the simulation time. Command the gripper open
        first, so that the controller's reference matches the reset fingers.
        With ``object_position`` the object starts there instead (for
        scenario offsets).
        """
        request = ResetWorld.Request()
        if object_position is not None:
            request.state_overrides.free_joints = [
                self._free_body(OBJECT_BODY, object_position, object_wxyz)
            ]
        response = self._call(self._reset, request, timeout=10.0)
        assert isinstance(response, ResetWorld.Response)
        if not response.success:
            raise RuntimeError(f'reset_world failed: {response.message}')

    def remove_support(self) -> None:
        """Move the support beside the gripper, so only the fingers hold the object."""
        height = self._support_height
        self._set_free_body(
            scenes.SUPPORT_BODY, (SUPPORT_PARKING_X, 0.0, height / 2), (1, 0, 0, 0)
        )

    def restore_support(self) -> None:
        """Put the support back under the grasp point, at rest."""
        height = self._support_height
        self._set_free_body(scenes.SUPPORT_BODY, (0.0, 0.0, height / 2), (1, 0, 0, 0))

    def place_object(
        self, position: tuple[float, float, float], wxyz: tuple[float, ...] = (1, 0, 0, 0)
    ) -> None:
        """Put the object at ``position`` with orientation ``wxyz``, at rest."""
        self._set_free_body(OBJECT_BODY, position, wxyz)

    def apply_load(
        self, force_n: tuple[float, float, float], window_s: float, timeout: float = 60.0
    ) -> LoadMeasurement:
        """
        Apply a world-frame force to the object for ``window_s`` of simulation time.

        The ExternalWrenchPlugin (0.1.4) rotates the requested force by the
        body's orientation, so the force is expressed in the object's frame
        at the start of the load (it then turns with the object; the
        headless evaluation keeps it in the world frame). The wrench lasts
        ``LOAD_MARGIN_S`` longer than the window, so that it still acts when
        the window ends although it starts a few milliseconds after the
        request. The displacement is measured from the last pose before the
        request to the last pose at or before ``window_s`` later.
        """
        start = self.latest()
        if start is None:
            raise RuntimeError('no object odometry yet')
        body_force = _rotate_into_body(np.array(force_n, dtype=np.float64), start.orientation)
        wrench = ExternalWrench()
        wrench.wrench.header.frame_id = OBJECT_BODY
        wrench.wrench.wrench.force.x = float(body_force[0])
        wrench.wrench.wrench.force.y = float(body_force[1])
        wrench.wrench.wrench.force.z = float(body_force[2])
        duration = window_s + LOAD_MARGIN_S
        seconds = math.floor(duration)
        wrench.duration = Duration(sec=seconds, nanosec=round((duration - seconds) * 1e9))
        response = self._call(
            self._apply,
            ApplyExternalWrench.Request(wrenches=ExternalWrenchArray(external_wrenches=[wrench])),
            timeout=timeout,
        )
        assert isinstance(response, ApplyExternalWrench.Response)
        self.wait_until(start.stamp + window_s, timeout)
        end = self.sample_at(start.stamp + window_s)
        assert end is not None
        return LoadMeasurement(
            displacement_m=float(np.linalg.norm(end.position - start.position)),
            start=start,
            end=end,
            applied=bool(response.success),
        )

    def start_load(
        self,
        force_n: tuple[float, float, float],
        window_s: float,
        segment_s: float = LOAD_SEGMENT_S,
        torque_nm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> tuple[SegmentedLoad, ObjectSample]:
        """
        Start a segmented load (``SegmentedLoad``) and return at once.

        Returns the load and the object pose before it, from which
        ``displacement`` measures the object's motion.
        """
        start = self.latest()
        if start is None:
            raise RuntimeError('no object odometry yet')
        load = SegmentedLoad(force_n, start.orientation, window_s, segment_s, torque_nm)
        return load.start(), start

    def wait_load(self, load: SegmentedLoad, timeout: float = 30.0) -> SegmentedLoadRecord:
        """Wait for ``load`` to end, receiving the object poses meanwhile."""
        if not self._wait(load.done, timeout):
            raise TimeoutError('the segmented load did not end')
        return load.record()

    def displacement(self, start: ObjectSample, stamp: float, timeout: float = 30.0) -> float:
        """Return the object's displacement from ``start`` to simulation time ``stamp``."""
        self.wait_until(stamp, timeout)
        end = self.sample_at(stamp)
        assert end is not None
        return float(np.linalg.norm(end.position - start.position))


def wrench_request(
    force_n: tuple[float, float, float], orientation: NDArray[np.float64], duration_s: float
) -> ApplyExternalWrench.Request:
    """Return the plugin request for a world-frame force on the object (w, x, y, z)."""
    body_force = _rotate_into_body(np.array(force_n, dtype=np.float64), orientation)
    return ApplyExternalWrench.Request(
        wrenches=ExternalWrenchArray(external_wrenches=[_wrench(body_force, duration_s)])
    )


def _wrench(
    body_force: NDArray[np.float64],
    duration_s: float,
    body_torque: NDArray[np.float64] | None = None,
) -> ExternalWrench:
    wrench = ExternalWrench()
    wrench.wrench.header.frame_id = OBJECT_BODY
    wrench.wrench.wrench.force.x = float(body_force[0])
    wrench.wrench.wrench.force.y = float(body_force[1])
    wrench.wrench.wrench.force.z = float(body_force[2])
    if body_torque is not None:
        wrench.wrench.wrench.torque.x = float(body_torque[0])
        wrench.wrench.wrench.torque.y = float(body_torque[1])
        wrench.wrench.wrench.torque.z = float(body_torque[2])
    seconds = math.floor(duration_s)
    wrench.duration = Duration(sec=seconds, nanosec=round((duration_s - seconds) * 1e9))
    return wrench


class SegmentedLoad:
    """
    A load on the object that does not block the simulator node (04B C10).

    ``start`` returns at once; a thread with its own node (simulation time)
    and executor requests consecutive wrenches of ``segment_s`` until
    ``window_s`` of wrench time has been requested, each when the previous
    one is answered. Magnitude and direction are those of ``apply_load``:
    the world-frame force is turned into the object's frame at the start of
    the load, once, so every segment pushes the same way. Between two
    segments there is no wrench for at most the round trip of a request
    (``SegmentedLoadRecord.gaps_s``); the load therefore lasts slightly
    longer in simulation time than ``window_s``. ``cancel`` stops after the
    current segment.
    """

    def __init__(
        self,
        force_n: tuple[float, float, float],
        orientation: NDArray[np.float64],
        window_s: float,
        segment_s: float = LOAD_SEGMENT_S,
        torque_nm: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        """
        Prepare the load; ``orientation`` is the object's (w, x, y, z).

        ``torque_nm`` (world frame, about the object's centre of mass) is
        turned into the object's frame like the force; it is zero for every
        scenario load, and only the targeted sensor validation (05C) sets it.
        """
        if window_s <= 0.0:
            raise ValueError('the load window must be positive')
        if segment_s < MIN_LOAD_SEGMENT_S:
            raise ValueError(f'segments shorter than {MIN_LOAD_SEGMENT_S} s are not supported')
        self._force = tuple(float(value) for value in force_n)
        self._body_force = _rotate_into_body(np.array(force_n, dtype=np.float64), orientation)
        self._body_torque = (
            _rotate_into_body(np.array(torque_nm, dtype=np.float64), orientation)
            if any(torque_nm)
            else None
        )
        self._window = window_s
        self._segment = segment_s
        self._segments: list[LoadSegment] = []
        self._error = ''
        self._start = math.nan
        self._cancelled = threading.Event()
        self._finished = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> SegmentedLoad:
        """Start the load in the background and return at once."""
        self._thread.start()
        return self

    def cancel(self) -> None:
        """Stop requesting wrenches; the current segment still runs out."""
        self._cancelled.set()

    def done(self) -> bool:
        """Return whether the load has ended."""
        return self._finished.is_set()

    def wait(self, timeout: float) -> SegmentedLoadRecord:
        """Wait for the load to end and return its record."""
        if not self._finished.wait(timeout):
            raise TimeoutError('the segmented load did not end')
        return self.record()

    def record(self) -> SegmentedLoadRecord:
        """Return the load's record so far."""
        return SegmentedLoadRecord(
            (self._force[0], self._force[1], self._force[2]),
            self._window,
            self._segment,
            self._start,
            tuple(self._segments),
            self._error,
        )

    def _run(self) -> None:
        node = rclpy.create_node(
            f'evaluator_load_{uuid.uuid4().hex[:8]}',
            parameter_overrides=[SIM_TIME],
        )
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        client = node.create_client(ApplyExternalWrench, APPLY_WRENCH)
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                self._error = f'{APPLY_WRENCH} not available'
                return
            clock = node.get_clock()
            deadline = time.monotonic() + 5.0
            while clock.now().nanoseconds == 0 and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            requested = 0.0
            while requested < self._window - 1e-9 and not self._cancelled.is_set():
                duration = min(self._segment, self._window - requested)
                sent = clock.now().nanoseconds * 1e-9
                if math.isnan(self._start):
                    self._start = sent
                future = client.call_async(
                    ApplyExternalWrench.Request(
                        wrenches=ExternalWrenchArray(
                            external_wrenches=[
                                _wrench(self._body_force, duration, self._body_torque)
                            ]
                        )
                    )
                )
                executor.spin_until_future_complete(future, timeout_sec=duration + 10.0)
                if not future.done():  # type: ignore[no-untyped-call]
                    self._error = 'no answer to a load segment'
                    return
                response = future.result()  # type: ignore[no-untyped-call]
                answered = clock.now().nanoseconds * 1e-9
                applied = bool(response.success)
                self._segments.append(LoadSegment(sent, answered, duration, applied))
                if not applied:
                    self._error = f'load segment refused: {response.message}'
                    return
                requested += duration
        finally:
            self._finished.set()
            executor.remove_node(node)
            node.destroy_node()  # type: ignore[no-untyped-call]

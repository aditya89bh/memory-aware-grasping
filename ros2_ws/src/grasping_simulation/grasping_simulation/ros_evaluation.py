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
  measures its displacement over the retention window.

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
from rclpy.node import Node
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

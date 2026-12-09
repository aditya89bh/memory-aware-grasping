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
Measure the EXPERIMENTAL controller-level stop (grasping_simulation.experimental_stop).

Not a supported operation and no safety claim: this measures whether a stop
inside the control loop is feasible in the simulated force_pid grippers.
For each gripper it launches the gripper with the gateway, the evaluator
tools (anchored support) and the stop prototype
(gripper_control.launch.py ... experimental_stop:=true) and runs, with the
development object ``cylinder_d30`` and the frozen profile's grasp command
(speed and effort; benchmarks/ros_retention/headless.py), each case
``--repetitions`` times:

- ``free``: the object moved out of the way; a closing goal to the fully
  closed position; stop at 40 % of the ramp (free movement);
- ``contact``: the grasp goal; stop when the joint, after moving at more
  than half the commanded speed, slows below a fifth of it (first contact,
  from the evaluator's actuator states);
- ``loaded``: the grasp completed, the support removed and a 5 N downward
  load applied; stop 1 s into a 3 s load.

From ``/evaluator/mujoco_actuators_states`` (simulator ground truth, the
experiment's own reading) it records the joint position, velocity and
actuator force from 0.5 s before the stop request to 2 s after it, and
reports: the switch's wall-clock latency and answer, the simulation time
until the joint stopped (speed below 2 % of the commanded speed), the
residual travel in the closing direction, any opening (travel towards open
beyond the settle tolerance), the actuator force before and after, the
object's displacement, and how the interrupted gateway goal ended. The
trajectory controller is then restored and the gripper opened.

    ROS_DOMAIN_ID=85 python benchmarks/controller_stop/stop.py --output results/controller_stop
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import asdict, dataclass, replace
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import ParallelGripperCommand
from grasping_simulation import scenes
from grasping_simulation.experimental_scenarios import load_scenarios
from grasping_simulation.experimental_stop import ControllerStop
from grasping_simulation.ros_evaluation import RosEvaluator
import numpy as np
import rclpy
from rclpy.action.client import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ros_retention'))
import headless  # noqa: E402  (benchmarks/ros_retention/headless.py)

OBJECT = 'cylinder_d30'  # development split
GRIPPERS = ('franka_hand', 'robotiq_2f85')
CASES = ('free', 'contact', 'loaded')
ACTUATOR_STATES = '/evaluator/mujoco_actuators_states'
# Fully closed native positions (no object): Franka finger at 0 m; Robotiq
# driver at its closing limit.
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
WINDOW_AFTER_S = 2.0
WINDOW_BEFORE_S = 0.5
LOAD_N = 5.0
LOAD_S = 3.0
STOP_INTO_LOAD_S = 1.0
OBJECT_AWAY = (0.3, 0.3, 0.02)  # on the floor, clear of the fingers and the support


@dataclass(frozen=True)
class StopMeasurement:
    """One stop, measured from the simulator's actuator states."""

    gripper: str
    case: str
    repetition: int
    switched: bool
    switch_message: str
    switch_wall_latency_s: float
    stopped_after_s: float | None  # sim time from request until |velocity| stays low
    residual_travel: float  # native, closing direction, request to end of window
    opening: float  # native, largest travel towards open after the request
    opened_unintentionally: bool
    force_before: float  # actuator force, mean over 0.2 s before the request
    force_after: float  # mean over the last 0.5 s of the window
    object_displacement_m: float  # request to end of window
    gateway_status: str  # how the interrupted gateway goal ended ('' if none)
    resumed: bool
    # Wall-clock time from the end of the measurement (after the resume) until
    # the gateway accepted the next goal (it reads the controller's state
    # periodically, so it rejects goals for a while after a switch).
    gateway_ready_after_resume_s: float | None = None


class Probe:
    """The experiment's node: gateway client, evaluator, actuator states, stop."""

    def __init__(self, gripper: str) -> None:
        """Create the node and its clients; spin it in a thread."""
        self.gripper = gripper
        self.joint = scenes.GRIPPERS[gripper].actuator
        self.node = rclpy.create_node('controller_stop_experiment')
        self.evaluator = RosEvaluator(
            self.node, scenes.pedestal_height(gripper, OBJECT), spin=False
        )
        self.stopper = ControllerStop(self.node, spin=False)
        self.gateway = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper/command'
        )
        self.samples: list[tuple[float, float, float, float]] = []
        self._lock = threading.Lock()
        self.node.create_subscription(
            JointState, ACTUATOR_STATES, self._on_states, qos_profile_sensor_data
        )
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_states(self, message: JointState) -> None:
        if self.joint not in message.name:
            return
        index = list(message.name).index(self.joint)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        with self._lock:
            self.samples.append(
                (
                    stamp,
                    float(message.position[index]),
                    float(message.velocity[index]),
                    float(message.effort[index]),
                )
            )
            del self.samples[:-20000]

    def latest(self) -> tuple[float, float, float, float]:
        """Return the latest (stamp, position, velocity, force) sample."""
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            with self._lock:
                if self.samples:
                    return self.samples[-1]
            time.sleep(0.01)
        raise TimeoutError(f'no {ACTUATOR_STATES}')

    def between(self, start: float, end: float) -> list[tuple[float, float, float, float]]:
        """Return the samples with stamps in [start, end]."""
        with self._lock:
            return [sample for sample in self.samples if start <= sample[0] <= end]

    def wait_sim(self, stamp: float, timeout: float = 30.0) -> None:
        """Wait until the simulation time reaches ``stamp``."""
        deadline = time.monotonic() + timeout
        while self.latest()[0] < stamp:
            if time.monotonic() > deadline:
                raise TimeoutError(f'simulation time {stamp:.3f} not reached')
            time.sleep(0.005)

    def send(
        self, position: float, speed: float, effort: float, ready_timeout: float = 0.0
    ) -> object:
        """
        Send a gateway goal; return its goal handle.

        With ``ready_timeout``, a rejected goal is sent again every 0.5 s
        for that long (the gateway rejects goals until the controllers and
        joint states are up).
        """
        if not self.gateway.wait_for_server(timeout_sec=30.0):  # type: ignore[no-untyped-call]
            raise TimeoutError('gateway action not available')
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.joint]
        goal.command.position = [position]
        goal.command.velocity = [speed]
        goal.command.effort = [effort]
        give_up = time.monotonic() + ready_timeout
        while True:
            sent = self.gateway.send_goal_async(goal)  # type: ignore[no-untyped-call]
            deadline = time.monotonic() + 10.0
            while not sent.done() and time.monotonic() < deadline:
                time.sleep(0.005)
            handle = sent.result()
            if handle is not None and handle.accepted:
                return handle
            if time.monotonic() > give_up:
                raise RuntimeError(f'gateway goal to {position} not accepted')
            time.sleep(0.5)

    @staticmethod
    def result(handle: object, timeout: float = 20.0) -> str:
        """Wait for a goal's result; return its status name."""
        future = handle.get_result_async()  # type: ignore[attr-defined]
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return 'no result'
        status = future.result().status
        names = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_ABORTED: 'aborted',
            GoalStatus.STATUS_CANCELED: 'canceled',
        }
        return names.get(status, str(status))

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=2.0)
        self.node.destroy_node()  # type: ignore[no-untyped-call]


def measure_stop(
    probe: Probe,
    case: str,
    repetition: int,
    speed: float,
    closing: float,
    tolerance: float,
    goal: object | None,
) -> StopMeasurement:
    """Stop now; measure the window after the request."""
    before = probe.latest()
    obj_before = probe.evaluator.latest()
    result = probe.stopper.stop()
    request = before[0]
    probe.wait_sim(request + WINDOW_AFTER_S)
    window = probe.between(request, request + WINDOW_AFTER_S)
    earlier = probe.between(request - 0.2, request)
    obj_after = probe.evaluator.latest()
    low = 0.02 * speed
    stopped: float | None = None
    for index, sample in enumerate(window):
        if all(abs(later[2]) < low for later in window[index:]):
            stopped = sample[0] - request
            break
    travel = [closing * (sample[1] - before[1]) for sample in window]
    opening = max([0.0, *(-value for value in travel)])
    status = probe.result(goal, timeout=10.0) if goal is not None else ''
    resumed = probe.stopper.resume().ok
    assert obj_before is not None and obj_after is not None
    return StopMeasurement(
        gripper=probe.gripper,
        case=case,
        repetition=repetition,
        switched=result.ok,
        switch_message=result.message,
        switch_wall_latency_s=result.answered_wall_s - result.requested_wall_s,
        stopped_after_s=stopped,
        residual_travel=travel[-1] if travel else 0.0,
        opening=opening,
        opened_unintentionally=opening > tolerance,
        force_before=statistics.fmean(s[3] for s in earlier) if earlier else float('nan'),
        force_after=statistics.fmean(
            s[3] for s in window if s[0] >= request + WINDOW_AFTER_S - 0.5
        ),
        object_displacement_m=float(np.linalg.norm(obj_after.position - obj_before.position)),
        gateway_status=status,
        resumed=resumed,
    )


def run_case(probe: Probe, case: str, repetition: int) -> StopMeasurement:
    """Run one case: open, place, move or grasp, stop, measure, restore, open."""
    scenarios = load_scenarios()
    scenario = next(
        s
        for s in scenarios.scenarios('development')
        if s.gripper == probe.gripper and s.object_name == OBJECT and s.repetition == 0
    )
    trial, _ = headless.headless_trial(scenario)
    settings = headless.SETTINGS[probe.gripper]
    closing = 1.0 if trial.target > trial.opened else -1.0
    probe.result(probe.send(trial.opened, trial.speed, trial.effort, ready_timeout=90.0))
    grasp_point = (0.0, 0.0, scenes.GRIPPERS[probe.gripper].grasp_height)
    probe.evaluator.reset(grasp_point)
    if case == 'free':
        probe.evaluator.place_object(OBJECT_AWAY)
    probe.evaluator.settle(0.5)
    if case == 'free':
        target = CLOSED[probe.gripper]
        start = probe.latest()
        goal = probe.send(target, trial.speed, trial.effort)
        ramp = abs(target - start[1]) / trial.speed
        probe.wait_sim(start[0] + 0.4 * ramp)
        measured = measure_stop(
            probe, case, repetition, trial.speed, closing, settings.settle_tolerance, goal
        )
    elif case == 'contact':
        goal = probe.send(trial.target, trial.speed, trial.effort)
        moving = False
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            velocity = abs(probe.latest()[2])
            moving = moving or velocity > 0.5 * trial.speed
            if moving and velocity < 0.2 * trial.speed:
                break
            time.sleep(0.001)
        measured = measure_stop(
            probe, case, repetition, trial.speed, closing, settings.settle_tolerance, goal
        )
    else:
        probe.result(probe.send(trial.target, trial.speed, trial.effort))
        probe.evaluator.remove_support()
        loading = threading.Thread(
            target=probe.evaluator.apply_load, args=((0.0, 0.0, -LOAD_N), LOAD_S), daemon=True
        )
        loaded = probe.evaluator.latest()
        assert loaded is not None
        loading.start()
        probe.wait_sim(loaded.stamp + STOP_INTO_LOAD_S)
        measured = measure_stop(
            probe, case, repetition, trial.speed, closing, settings.settle_tolerance, None
        )
        loading.join(timeout=30.0)
        probe.evaluator.restore_support()
    began = time.monotonic()
    reopen = probe.send(trial.opened, trial.speed, trial.effort, ready_timeout=30.0)
    measured = replace(measured, gateway_ready_after_resume_s=time.monotonic() - began)
    probe.result(reopen)
    return measured


@contextmanager
def simulation(gripper: str, log: Path) -> Iterator[None]:
    """Launch the gripper with the gateway, evaluator tools and stop prototype."""
    with log.open('ab') as stream:
        process = subprocess.Popen(
            [
                'ros2',
                'launch',
                'grasping_control',
                'gripper_control.launch.py',
                f'system:={gripper}',
                f'object:={OBJECT}',
                'actuation:=force_pid',
                'evaluator_tools:=true',
                'support:=anchored',
                'experimental_stop:=true',
            ],
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            yield
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def main(argv: Sequence[str] | None = None) -> int:
    """Run every case for each gripper; write stop.jsonl."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repetitions', type=int, default=3)
    parser.add_argument('--gripper', action='append', choices=GRIPPERS, default=[])
    args = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    args.output.mkdir(parents=True, exist_ok=True)
    measurements: list[StopMeasurement] = []
    rclpy.init()
    try:
        for gripper in args.gripper or GRIPPERS:
            with simulation(gripper, args.output / 'launch.log'):
                probe = Probe(gripper)
                try:
                    probe.evaluator.wait_ready(90.0)
                    probe.stopper.wait_loaded(90.0)
                    for case in CASES:
                        for repetition in range(args.repetitions):
                            measured = run_case(probe, case, repetition)
                            measurements.append(measured)
                            print(json.dumps(asdict(measured)), flush=True)
                finally:
                    probe.close()
    finally:
        try_shutdown()
    with (args.output / 'stop.jsonl').open('w', encoding='utf-8') as stream:
        for measured in measurements:
            stream.write(json.dumps(asdict(measured)) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())

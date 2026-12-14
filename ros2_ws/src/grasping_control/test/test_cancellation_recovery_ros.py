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
Cancellation and recovery through the gripper command gateway, on both grippers.

For each simulated gripper with its default actuation, and for the Robotiq
with the servo (launch parametrised by ``system`` and ``actuation``):

- a client cancellation during motion ends the goal as ``canceled`` and the
  joint stops short of the target;
- cancelling a finished goal changes nothing;
- after a timeout, repeated timeouts, a cancellation or a controller
  deactivated during execution, the gateway reports ready again and the next
  goal reaches its target;
- a goal whose controller is deactivated during execution ends: at once as
  ``execution_failed`` (joint_trajectory_controller aborts it), or as
  ``timeout`` at the execution deadline (parallel_gripper_controller does not
  end it), instead of waiting forever.
"""

from functools import partial
import json
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import SwitchController
from grasping_control.limits import load_limits
from grasping_control.ros_testing import send_command, wait_at_rest, wait_for_gateway_ready
from grasping_simulation.ros_testing import (
    call_service,
    JointStateMonitor,
    spin_until,
)
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.client import Client
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
EXECUTION_TIMEOUT = 3.0  # s, set for every test
CANCEL_TIMEOUT = 2.0  # s, the default
# (system, actuation) launched: each gripper with its default (force_pid,
# trajectory backend), and the Robotiq with the servo (parallel_gripper
# backend), which gripper_control.launch.py still supports.
CONFIGURATIONS = [
    ('franka_hand', 'force_pid'),
    ('robotiq_2f85', 'force_pid'),
    ('robotiq_2f85', 'servo'),
]
# Time into a full closing stroke at which a client cancels: the servo closes
# the Robotiq in about 0.45 s; force_pid strokes take 0.8 s at default speed.
# The trajectory backend (force_pid) closes at the minimum speed during the
# cancellation test: a full stroke takes 8 s on both grippers
# (config/grippers.yaml). The servo backend accepts no speed; its position
# actuator closes the Robotiq to 90 % of the stroke 0.25 s after acceptance.
# Share of the stroke the fingers must have moved before the controller is
# deactivated, and how long to wait for it (wall time).
MOVED_FRACTION = 0.05
START_TIMEOUT = 5.0  # s
SLOWEST = {'franka_hand': 0.005, 'robotiq_2f85': 0.1}
SERVO_NINETY_PERCENT = 0.25  # s after acceptance, measured
# Tolerances on the final position after recovery (native units).
TOLERANCE = {'franka_hand': 1e-3, 'robotiq_2f85': 0.02}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, actuation', CONFIGURATIONS
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, actuation: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'actuation': actuation}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestCancellationRecovery(unittest.TestCase):
    """Cancellation, timeout and controller-loss recovery."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    parameters: Client
    switch: Client
    outcomes: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_cancellation_recovery')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.outcomes = []
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 20)
        cls.parameters = cls.node.create_client(
            SetParameters, '/gripper_command_gateway/set_parameters'
        )
        cls.switch = cls.node.create_client(
            SwitchController, '/controller_manager/switch_controller'
        )
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_outcome(cls, message: String) -> None:
        cls.outcomes.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def setUp(self) -> None:
        self._set('execution_timeout', EXECUTION_TIMEOUT)

    # Helpers -------------------------------------------------------------

    def _set(self, name: str, value: float) -> None:
        parameter = Parameter(name, value=value)  # type: ignore[no-untyped-call]
        message = parameter.to_parameter_msg()  # type: ignore[no-untyped-call]
        response = call_service(
            self.node, self.parameters, SetParameters.Request(parameters=[message]), 5.0
        )
        assert isinstance(response, SetParameters.Response)
        self.assertTrue(response.results[0].successful)

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
        )
        response = call_service(self.node, self.switch, request, 10.0)
        assert isinstance(response, SwitchController.Response)
        self.assertTrue(response.ok)

    def _limits(self, system: str) -> tuple[str, float, float]:
        limits = load_limits()[system]
        return limits.joint, limits.position.low, limits.position.high

    def _position(self, joint: str) -> float:
        position = self.joints.position(joint)
        assert position is not None
        return position

    def _settle(self, seconds: float) -> None:
        spin_until(self.node, lambda: False, seconds)

    def _start(self, target: float, velocity: float | None = None) -> ClientGoalHandle:
        wait_for_gateway_ready(self.node, timeout=10.0)
        command = JointState(position=[target])
        if velocity is not None:
            command.velocity = [velocity]
        future = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=command)
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        handle: ClientGoalHandle = future.result()
        self.assertTrue(handle.accepted)
        return handle

    def _wait_result(self, handle: ClientGoalHandle, timeout: float) -> int:
        future = handle.get_result_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), 'goal did not end')
        return int(future.result().status)

    def _outcome_after(self, count: int) -> dict[str, object]:
        self.assertTrue(spin_until(self.node, partial(self._outcomes_exceed, count), 5.0))
        return self.outcomes[-1]

    def _outcomes_exceed(self, count: int) -> bool:
        return len(self.outcomes) > count

    def _assert_recovered(self, system: str, target: float) -> None:
        """Check that the gateway is ready and the next goal reaches ``target``."""
        joint = self._limits(system)[0]
        wait_for_gateway_ready(self.node, timeout=5.0)
        count = len(self.outcomes)
        outcome = send_command(self.node, self.gateway, target, GOAL_TIMEOUT)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self._outcome_after(count)['outcome'], 'succeeded')
        self._settle(0.5)
        self.assertAlmostEqual(self._position(joint), target, delta=TOLERANCE[system])

    def _open(self, system: str) -> None:
        self._assert_recovered(system, self._limits(system)[1])

    # Tests ---------------------------------------------------------------

    def test_cancel_during_motion(self, system: str, actuation: str) -> None:
        joint, opened, closed = self._limits(system)
        span = closed - opened
        self._open(system)
        count = len(self.outcomes)
        # Cancel once the joint is seen moving, not after a fixed delay: on a
        # loaded host a fixed delay can end before the motion has started (a
        # CI run cancelled at 0 mm) or after it has nearly finished.
        slow = SLOWEST[system] if actuation == 'force_pid' else None
        if slow is not None:
            # The slow ramp lasts span / slow (8 s for the Robotiq), longer
            # than EXECUTION_TIMEOUT. The test is about the cancellation, so
            # the execution deadline must not end the goal first: on a loaded
            # host the joint can take seconds to be seen moving (a CI run
            # aborted the goal at its 3 s deadline before the cancellation).
            self._set('execution_timeout', span / slow + EXECUTION_TIMEOUT)
            self.addCleanup(self._set, 'execution_timeout', EXECUTION_TIMEOUT)
        handle = self._start(closed, slow)
        accepted = time.monotonic()
        moving = partial(self._moved_beyond, joint, opened + 2 * TOLERANCE[system])
        self.assertTrue(spin_until(self.node, moving, 5.0), 'the joint did not move')
        cancel = handle.cancel_goal_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        self.assertEqual(self._wait_result(handle, 5.0), GoalStatus.STATUS_CANCELED)
        confirmed = time.monotonic() - accepted
        self.assertEqual(self._outcome_after(count)['outcome'], 'canceled')
        at_confirmation = self._position(joint)
        self._settle(1.0)
        stopped = self._position(joint)
        print(f'{system} ({actuation}): cancel confirmed {confirmed:.3f} s after acceptance')
        # The fingers left the start, and they stay where the cancellation
        # stopped them: no further motion towards the target.
        self.assertGreater(stopped, opened + TOLERANCE[system])
        self.assertLess(stopped, at_confirmation + TOLERANCE[system])
        self.assertLess(stopped, closed - TOLERANCE[system])
        # Well short of the target. At the minimum speed the cancellation has
        # 8 s to take effect. The servo stroke is too fast for a guarantee: a
        # confirmation later than the servo's 90 % time cannot be mid-stroke.
        if actuation == 'force_pid' or confirmed < SERVO_NINETY_PERCENT:
            self.assertLess(stopped, closed - 0.1 * span)
        self._assert_recovered(system, opened)

    def _moved_beyond(self, joint: str, position: float) -> bool:
        current = self.joints.position(joint)
        return current is not None and current > position

    def test_cancel_after_completion_has_no_effect(self, system: str) -> None:
        joint, opened, closed = self._limits(system)
        middle = (opened + closed) / 2
        self._open(system)
        handle = self._start(middle)
        self.assertEqual(self._wait_result(handle, GOAL_TIMEOUT), GoalStatus.STATUS_SUCCEEDED)
        self._settle(0.3)
        before = self._position(joint)
        cancel = handle.cancel_goal_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        # The goal is already terminal: nothing is cancelled.
        self.assertEqual(len(cancel.result().goals_canceling), 0)
        self._settle(0.5)
        self.assertAlmostEqual(self._position(joint), before, delta=TOLERANCE[system])

    def test_recovery_after_repeated_timeouts(self, system: str) -> None:
        _, opened, closed = self._limits(system)
        self._open(system)
        self._set('execution_timeout', 0.05)
        joint = self._limits(system)[0]
        for index in range(5):
            count = len(self.outcomes)
            # The far end, so that the motion lasts longer than the deadline.
            position = wait_at_rest(self.node, self.joints, joint, TOLERANCE[system])
            middle = (opened + closed) / 2
            target = closed if position < middle else opened
            outcome = send_command(self.node, self.gateway, target, GOAL_TIMEOUT)
            self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED, index)
            report = self._outcome_after(count)
            self.assertEqual(report['outcome'], 'timeout', index)
            # The forwarded goal was cancelled, or (on a loaded host, where the
            # deadline is enforced late) it had already ended; either way the
            # gateway confirmed its end.
            self.assertRegex(
                str(report['detail']), 'cancelled|before the cancellation took effect', index
            )
            self.assertNotIn('not confirmed', str(report['detail']), index)
        self._set('execution_timeout', EXECUTION_TIMEOUT)
        self._assert_recovered(system, closed)
        self._assert_recovered(system, opened)

    def test_controller_lost_during_execution(self, system: str, actuation: str) -> None:
        joint, opened, closed = self._limits(system)
        self._open(system)
        count = len(self.outcomes)
        before = self._position(joint)
        handle = self._start(closed)
        started = time.monotonic()
        # Deactivate the controller once the fingers move, i.e. once the
        # controller executes the goal. A fixed wait (0.05 s) was not enough
        # on a CPU-starved host: the gateway first sets the effort limit
        # through the simulator's parameter service, which took up to 0.75 s
        # there, so the controller was deactivated before it had the
        # trajectory and the test measured a rejection, not a loss (05B C18).
        moved = MOVED_FRACTION * abs(closed - opened)
        self.assertTrue(
            spin_until(
                self.node, lambda: abs(self._position(joint) - before) > moved, START_TIMEOUT
            ),
            f'the fingers did not start moving within {START_TIMEOUT} s',
        )
        self._switch([], ['gripper_controller'])
        # The loss is reported promptly once the controller is deactivated:
        # measured from the switch's completion, not from its request, which
        # controller_manager can answer late on a loaded host (a CI run took
        # about 3 s).
        switched = time.monotonic()
        try:
            status = self._wait_result(handle, EXECUTION_TIMEOUT + CANCEL_TIMEOUT + 5.0)
            elapsed = time.monotonic() - started
            report = self._outcome_after(count)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED, report)
            if actuation == 'force_pid':
                # joint_trajectory_controller aborts its goal when deactivated.
                self.assertEqual(report['outcome'], 'execution_failed')
                self.assertLess(time.monotonic() - switched, 1.0)
            else:
                # parallel_gripper_controller 4.43.1 does not end its goal when
                # deactivated; the gateway's execution deadline ends it.
                self.assertEqual(report['outcome'], 'timeout')
                self.assertGreaterEqual(elapsed, EXECUTION_TIMEOUT - 0.5)
            self.assertLess(
                elapsed, EXECUTION_TIMEOUT + CANCEL_TIMEOUT + 1.0
            )  # + acceptance latency
            print(f'{system} ({actuation}): controller lost -> {report} after {elapsed:.2f} s')
        finally:
            self._switch(['gripper_controller'], [])
        self._assert_recovered(system, opened)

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
Execution deadlines and outcomes of the gripper command gateway.

Launches the simulated Franka hand with the gateway and checks that:

- a goal that finishes in time ends as ``succeeded``;
- with an execution deadline shorter than the motion, the goal ends as
  ``timeout`` (action ABORTED), the forwarded goal is cancelled and the
  fingers stop short of the target;
- a goal replaced by a newer one ends as ``preempted`` (ABORTED), distinct
  from a client cancellation;
- invalid timeouts are refused at run time.

Each outcome is read from ``/gripper/command_outcomes``.
"""

import json
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_simulation.ros_testing import (
    call_service,
    JointStateMonitor,
    spin_until,
)
import launch
import launch.actions
import launch_testing.actions
import launch_testing.markers
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action.client import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
JOINT = 'finger_joint1'
OPEN, CLOSED = 0.04, 0.0
SLOW = 0.01  # m/s per finger: the 0.04 m stroke takes STROKE seconds
STROKE = (OPEN - CLOSED) / SLOW
DEADLINE = 0.5  # s after acceptance, well inside the stroke


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': 'franka_hand'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestDeadlines(unittest.TestCase):
    """Bounded execution and outcome reporting."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    parameters: Client
    outcomes: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_deadlines')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.outcomes = []
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 10)
        cls.parameters = cls.node.create_client(
            SetParameters, '/gripper_command_gateway/set_parameters'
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
        self.assertTrue(self._set('execution_timeout', 10.0))

    def _set(self, name: str, value: float) -> bool:
        parameter = Parameter(name, value=value)  # type: ignore[no-untyped-call]
        message = parameter.to_parameter_msg()  # type: ignore[no-untyped-call]
        request = SetParameters.Request(parameters=[message])
        response = call_service(self.node, self.parameters, request, 5.0)
        assert isinstance(response, SetParameters.Response)
        return bool(response.results[0].successful)

    def _next_outcome(self, count: int) -> dict[str, object]:
        self.assertTrue(spin_until(self.node, lambda: len(self.outcomes) > count, 5.0))
        return self.outcomes[count]

    def _move(self, target: float) -> None:
        self.assertTrue(send_command(self.node, self.gateway, target, GOAL_TIMEOUT).reached_goal)
        spin_until(self.node, lambda: False, 0.3)

    def test_goal_in_time_succeeds(self) -> None:
        self._move(OPEN)
        count = len(self.outcomes)
        outcome = send_command(self.node, self.gateway, CLOSED, GOAL_TIMEOUT)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        report = self._next_outcome(count)
        self.assertEqual(report['outcome'], 'succeeded')
        duration = report['duration']
        assert isinstance(duration, float)
        self.assertLess(duration, 10.0)

    def test_expired_deadline_cancels_the_goal(self) -> None:
        self._move(OPEN)
        # The deadline must expire while the trajectory is still running.
        # The gateway notices expiry in executor callbacks, which a loaded
        # host can delay by a large fraction of a second (0.27 s observed on
        # CI, enough to outlast a 0.4 s stroke at the maximum speed). At the
        # slow speed the stroke takes 4 s, so a 0.5 s deadline expires with
        # 3.5 s of motion left: far more than any scheduling delay, and the
        # outcome no longer depends on how promptly the timer runs.
        self.assertTrue(self._set('execution_timeout', DEADLINE))
        count = len(self.outcomes)
        outcome = send_command(self.node, self.gateway, CLOSED, GOAL_TIMEOUT, velocity=SLOW)
        self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
        report = self._next_outcome(count)
        self.assertEqual(report['outcome'], 'timeout')
        # The trajectory was cancelled during the ramp, and confirmed.
        self.assertIn('during the ramp; trajectory cancelled', str(report['detail']))
        duration = report['duration']
        assert isinstance(duration, float)
        self.assertGreaterEqual(duration, DEADLINE)
        self.assertLess(duration, STROKE)
        # The controller stops at the position reached when cancelled: it had
        # moved, no further than the ramp could have taken it by the time the
        # goal ended (plus 3 mm of lag and settling), and short of the target.
        spin_until(self.node, lambda: False, 1.0)
        position = self.joints.position(JOINT)
        assert position is not None
        self.assertLess(position, OPEN - 0.001)
        self.assertLessEqual(OPEN - position, SLOW * duration + 0.003)
        self.assertGreater(position, CLOSED + 0.002)  # the goal tolerance

    def test_preempted_goal_is_distinguished(self) -> None:
        self._move(OPEN)
        count = len(self.outcomes)
        wait_for_gateway_ready(self.node, timeout=10.0)
        first = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=JointState(position=[CLOSED]))
        )
        rclpy.spin_until_future_complete(self.node, first, timeout_sec=5.0)
        first_handle = first.result()
        self.assertTrue(first_handle.accepted)
        spin_until(self.node, lambda: False, 0.05)
        second = send_command(self.node, self.gateway, 0.03, GOAL_TIMEOUT)
        self.assertEqual(second.status, GoalStatus.STATUS_SUCCEEDED)
        first_result = first_handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, first_result, timeout_sec=5.0)
        self.assertEqual(first_result.result().status, GoalStatus.STATUS_ABORTED)
        spin_until(self.node, lambda: len(self.outcomes) >= count + 2, 5.0)
        self.assertEqual(
            sorted(str(report['outcome']) for report in self.outcomes[count:]),
            ['preempted', 'succeeded'],
        )

    def test_invalid_timeouts_are_refused(self) -> None:
        for name in ('execution_timeout', 'acceptance_timeout', 'cancel_timeout'):
            for value in (0.0, -1.0, float('nan'), float('inf')):
                self.assertFalse(self._set(name, value), (name, value))

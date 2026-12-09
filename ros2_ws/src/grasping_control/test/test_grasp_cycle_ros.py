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
A complete grasp cycle through gripper_control.launch.py, as a client sees it.

For each gripper with its default actuation (force_pid), and the Robotiq
with the servo, with the 50 mm cylinder at the grasp point, one client:

1. opens the gripper;
2. sends an invalid goal, which is rejected without motion;
3. grasps the object (with a speed and an effort limit where supported):
   the goal succeeds, the fingers stop at the object, and they hold there;
4. replaces a release goal with another one: the first ends as
   ``preempted``, the second succeeds;
5. cancels a closing goal mid-stroke, then opens again.

Across the cycle, every accepted goal ends in exactly one outcome message
with its goal id, and every rejected goal in one rejection message. The
individual behaviours are covered in depth by the other gateway tests; this
test checks that they compose in one session.
"""

import json
import math
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import load_limits
from grasping_control.ros_testing import wait_at_rest, wait_for_gateway_ready
from grasping_simulation.ros_testing import JointStateMonitor, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient, ClientGoalHandle
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
CONFIGURATIONS = [
    ('franka_hand', 'force_pid'),
    ('robotiq_2f85', 'force_pid'),
    ('robotiq_2f85', 'servo'),
]
OPEN = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
PARTIAL = {'franka_hand': 0.035, 'robotiq_2f85': 0.1}
# Grasp inputs (force_pid): the fastest speed and a non-default effort.
GRASP = {'franka_hand': (0.1, 40.0), 'robotiq_2f85': (1.5, 2.5)}
TOLERANCE = {'franka_hand': 1e-3, 'robotiq_2f85': 0.02}  # m or rad
STILL = {'franka_hand': 1e-4, 'robotiq_2f85': 1e-3}
CANCEL_AFTER = {'servo': 0.1, 'force_pid': 0.2}  # s into a closing stroke


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, actuation', CONFIGURATIONS
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, actuation: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'actuation': actuation, 'object': 'cylinder_d50'}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments=arguments.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestGraspCycle(unittest.TestCase):
    """The gateway's behaviours compose over one client session."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    outcomes: list[dict[str, object]]
    rejections: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_grasp_cycle')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.outcomes = []
        cls.rejections = []
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 50)
        cls.node.create_subscription(String, '/gripper/command_rejections', cls._on_rejection, 50)
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_outcome(cls, message: String) -> None:
        cls.outcomes.append(json.loads(message.data))

    @classmethod
    def _on_rejection(cls, message: String) -> None:
        cls.rejections.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    # Helpers -------------------------------------------------------------

    def _send(
        self, position: float, speed: float | None = None, effort: float | None = None
    ) -> ClientGoalHandle:
        command = JointState(position=[position])
        if speed is not None:
            command.velocity = [speed]
        if effort is not None:
            command.effort = [effort]
        wait_for_gateway_ready(self.node, timeout=10.0)
        future = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=command)
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        handle: ClientGoalHandle = future.result()
        return handle

    def _result(self, handle: ClientGoalHandle) -> tuple[int, ParallelGripperCommand.Result]:
        future = handle.get_result_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=GOAL_TIMEOUT)
        self.assertTrue(future.done(), 'goal did not end')
        response = future.result()
        return int(response.status), response.result

    def _position(self, joint: str) -> float:
        position = self.joints.position(joint)
        assert position is not None
        return position

    def _report_of(self, handle: ClientGoalHandle) -> dict[str, object]:
        goal_id = bytes(handle.goal_id.uuid).hex()

        def found() -> bool:
            return any(report['goal_id'] == goal_id for report in self.outcomes)

        self.assertTrue(spin_until(self.node, found, 5.0), 'no outcome message')
        (report,) = [report for report in self.outcomes if report['goal_id'] == goal_id]
        return report

    def _move(self, system: str, target: float) -> None:
        handle = self._send(target)
        self.assertTrue(handle.accepted)
        status, _ = self._result(handle)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        joint = load_limits()[system].joint
        position = wait_at_rest(self.node, self.joints, joint, STILL[system])
        self.assertAlmostEqual(position, target, delta=TOLERANCE[system])

    # The cycle -----------------------------------------------------------

    def test_grasp_cycle(self, system: str, actuation: str) -> None:
        joint = load_limits()[system].joint
        opened, closed = OPEN[system], CLOSED[system]
        span = abs(closed - opened)
        outcomes_before, rejections_before = len(self.outcomes), len(self.rejections)
        accepted: list[ClientGoalHandle] = []

        # 1. Open.
        self._move(system, opened)

        # 2. An invalid goal is rejected, with its reason, without motion.
        before = self._position(joint)
        handle = self._send(math.nan)
        self.assertFalse(handle.accepted)
        self.assertTrue(
            spin_until(self.node, lambda: len(self.rejections) > rejections_before, 5.0)
        )
        spin_until(self.node, lambda: False, 0.5)
        self.assertAlmostEqual(self._position(joint), before, delta=STILL[system])

        # 3. Grasp the cylinder and hold it.
        speed, effort = GRASP[system] if actuation == 'force_pid' else (None, None)
        handle = self._send(closed, speed, effort)
        self.assertTrue(handle.accepted)
        accepted.append(handle)
        status, result = self._result(handle)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.stalled)
        self.assertFalse(result.reached_goal)
        report = self._report_of(handle)
        self.assertEqual(report['outcome'], 'succeeded')
        if actuation == 'force_pid':
            self.assertEqual((report['speed'], report['effort']), (speed, effort))
        grasped = wait_at_rest(self.node, self.joints, joint, STILL[system])
        self.assertGreater(abs(grasped - opened), 0.1 * span)  # moved
        self.assertGreater(abs(closed - grasped), 0.1 * span)  # stopped by the object
        spin_until(self.node, lambda: False, 1.0)
        self.assertAlmostEqual(self._position(joint), grasped, delta=STILL[system] * 10)

        # 4. A release goal replaced by another one.
        first = self._send(opened)
        self.assertTrue(first.accepted)
        accepted.append(first)
        spin_until(self.node, lambda: False, 0.05)
        second = self._send(PARTIAL[system])
        self.assertTrue(second.accepted)
        accepted.append(second)
        self.assertEqual(self._result(second)[0], GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self._result(first)[0], GoalStatus.STATUS_ABORTED)
        self.assertEqual(self._report_of(first)['outcome'], 'preempted')
        self.assertEqual(self._report_of(second)['outcome'], 'succeeded')

        # 5. Open, cancel a closing goal mid-stroke, open again.
        self._move(system, opened)
        handle = self._send(closed)
        self.assertTrue(handle.accepted)
        accepted.append(handle)
        spin_until(self.node, lambda: False, CANCEL_AFTER[actuation])
        cancel = handle.cancel_goal_async()  # type: ignore[no-untyped-call]
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        # A refused cancellation means the goal had already ended: the test
        # process or the gateway stalled for the whole stroke. Say so, rather
        # than report only the final status (04A, CI "4 != 5").
        self.assertTrue(cancel.done(), 'no answer to the cancellation within 5 s')
        self.assertTrue(
            cancel.result().goals_canceling,
            'cancellation refused: the goal had ended before it arrived',
        )
        self.assertEqual(self._result(handle)[0], GoalStatus.STATUS_CANCELED)
        self.assertEqual(self._report_of(handle)['outcome'], 'canceled')
        self._move(system, opened)

        # Accounting: the three _move goals and the four above, one outcome
        # each; one rejection.
        spin_until(self.node, lambda: len(self.outcomes) >= outcomes_before + 7, 5.0)
        spin_until(self.node, lambda: False, 0.5)  # no late or duplicate outcome
        reports = self.outcomes[outcomes_before:]
        self.assertEqual(len(reports), 7, reports)
        self.assertEqual(len({report['goal_id'] for report in reports}), 7)
        for handle in accepted:
            self._report_of(handle)  # exactly one each
        self.assertEqual(len(self.rejections) - rejections_before, 1)

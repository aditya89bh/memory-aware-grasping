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
Rigid-object contact of the Franka hand through ROS 2.

The hand is launched with the 50 mm cylinder between its fingers
(``object:=cylinder_d50``). Closing on the object stalls the controller at
the object's width, which is what a client observes of a grasp: the gripper
action result and /joint_states. Findings are recorded in
docs/simulation/franka-hand.md.
"""

from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_simulation.ros_testing import (
    GripperCommandOutcome,
    JointStateMonitor,
    send_gripper_command,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'
GOAL_TIMEOUT = 20.0
STROKE = 0.04  # m per finger
HALF_WIDTH = 0.025  # m, cylinder_d50
FINGERS = ('finger_joint1', 'finger_joint2')


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'franka_hand', 'object': 'cylinder_d50'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestFrankaObjectContact(unittest.TestCase):
    """Grasping a rigid cylinder with the simulated Franka hand."""

    node: Node
    gripper: ActionClient
    joints: JointStateMonitor

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_franka_object_contact')
        cls.gripper = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, GRIPPER_ACTION
        )
        cls.joints = JointStateMonitor(cls.node)
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def test_1_fingers_start_open_around_the_object(self) -> None:
        self.assertTrue(spin_until(self.node, lambda: self.joints.latest is not None, 10.0))
        for joint in FINGERS:
            position = self.joints.position(joint)
            assert position is not None
            self.assertAlmostEqual(position, STROKE, delta=1e-4)

    def _command(self, position: float) -> GripperCommandOutcome:
        return send_gripper_command(self.node, self.gripper, position, GOAL_TIMEOUT)

    def test_closing_stalls_at_the_object(self) -> None:
        for goal in (0.0, 0.02):
            outcome = self._command(goal)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, goal)
            self.assertTrue(outcome.stalled, goal)
            self.assertFalse(outcome.reached_goal, goal)
            assert outcome.position is not None
            self.assertTrue(HALF_WIDTH - 5e-4 < outcome.position < HALF_WIDTH, outcome)
            # Both fingers rest on the object, symmetrically.
            positions = [self.joints.position(joint) for joint in FINGERS]
            for position in positions:
                assert position is not None
                self.assertTrue(HALF_WIDTH - 5e-4 < position < HALF_WIDTH, positions)
            self.assertTrue(self._command(STROKE).reached_goal)

    def test_goals_short_of_the_object_are_reached(self) -> None:
        outcome = self._command(0.03)
        self.assertTrue(outcome.reached_goal)
        self.assertFalse(outcome.stalled)
        self.assertTrue(self._command(STROKE).reached_goal)

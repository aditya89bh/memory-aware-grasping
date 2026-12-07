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
Rigid-object contact of the Robotiq 2F-85 through ROS 2.

The gripper is launched with the 50 mm cylinder between its fingers
(``object:=cylinder_d50``). Closing on the object stalls the controller at
the driver angle set by the object's width, which is what a client observes of a grasp: the gripper
action result and /joint_states. Findings are recorded in
docs/simulation/robotiq-2f85.md.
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
OPEN = 0.0  # rad, driver
CLOSED = 0.8  # rad, driver
AT_OBJECT = 0.340  # rad, driver angle at rest on cylinder_d50 (MuJoCo bindings)


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'robotiq_2f85', 'object': 'cylinder_d50'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRobotiqObjectContact(unittest.TestCase):
    """Grasping a rigid cylinder with the simulated Robotiq 2F-85."""

    node: Node
    gripper: ActionClient
    joints: JointStateMonitor

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_robotiq_object_contact')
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

    def test_1_gripper_starts_open_around_the_object(self) -> None:
        self.assertTrue(spin_until(self.node, lambda: self.joints.latest is not None, 10.0))
        position = self.joints.position('left_driver_joint')
        assert position is not None
        self.assertAlmostEqual(position, OPEN, delta=0.01)

    def _command(self, position: float) -> GripperCommandOutcome:
        return send_gripper_command(self.node, self.gripper, position, GOAL_TIMEOUT)

    def test_closing_stalls_at_the_object(self) -> None:
        for goal in (CLOSED, 0.6):
            outcome = self._command(goal)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, goal)
            self.assertTrue(outcome.stalled, goal)
            self.assertFalse(outcome.reached_goal, goal)
            assert outcome.position is not None
            self.assertAlmostEqual(outcome.position, AT_OBJECT, delta=0.01)
            position = self.joints.position('left_driver_joint')
            assert position is not None
            self.assertAlmostEqual(position, AT_OBJECT, delta=0.01)
            self.assertTrue(self._command(OPEN).reached_goal)

    def test_goals_short_of_the_object_are_reached(self) -> None:
        outcome = self._command(0.25)
        self.assertTrue(outcome.reached_goal)
        self.assertFalse(outcome.stalled)
        self.assertTrue(self._command(OPEN).reached_goal)

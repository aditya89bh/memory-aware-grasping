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
Evaluator ground truth is kept apart from what a controller may observe.

With a grasp test object in the scene (both grippers, ``cylinder_d50``):

- simulator ground truth is published only under ``/evaluator``: the
  object's pose and twist (``/evaluator/object_odometry``) and the MuJoCo
  actuator states and forces (``/evaluator/mujoco_actuators_states``);
- no other node subscribes to those topics, and the ros2_control hardware
  exports no interface about the object, so no controller can read it;
- the ground truth is consistent with the scene: the object starts at the
  grasp point and is not displaced by a centred grasp.

See "Evaluator ground truth" in docs/design-decisions/0003-simulation-architecture.md.
"""

from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import ListHardwareInterfaces
from grasping_simulation.ros_testing import (
    call_service,
    send_gripper_command,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
EVALUATOR_TOPICS = ('/evaluator/object_odometry', '/evaluator/mujoco_actuators_states')
# Gripper system -> (grasp height of the object centre, m; closing goal).
ACTUATED_JOINT = {'franka_hand': 'finger_joint1', 'robotiq_2f85': 'left_driver_joint'}
SYSTEMS = {'franka_hand': (0.147, 0.0), 'robotiq_2f85': (0.158, 0.8)}


@pytest.mark.launch_test
@launch_testing.parametrize('system', sorted(SYSTEMS))  # type: ignore[untyped-decorator]
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': system, 'object': 'cylinder_d50'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestEvaluatorGroundTruth(unittest.TestCase):
    """Ground truth is published for the evaluator only."""

    node: Node
    odometry: list[Odometry]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_evaluator_ground_truth')
        cls.odometry = []
        cls.node.create_subscription(
            Odometry, '/evaluator/object_odometry', cls.odometry.append, 10
        )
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

    def test_ground_truth_is_only_under_evaluator(self) -> None:
        def all_listed() -> bool:
            topics = {name for name, _ in self.node.get_topic_names_and_types()}
            return all(topic in topics for topic in EVALUATOR_TOPICS)

        self.assertTrue(spin_until(self.node, all_listed, 10.0))
        topics = {name for name, _ in self.node.get_topic_names_and_types()}
        self.assertNotIn('/mujoco_actuators_states', topics)
        outside = [t for t in topics if not t.startswith('/evaluator/')]
        for word in ('object', 'actuator', 'contact', 'odom'):
            self.assertFalse([t for t in outside if word in t], (word, outside))

    def test_actuator_states_are_published(self, system: str) -> None:
        received: list[JointState] = []
        subscription = self.node.create_subscription(
            JointState, '/evaluator/mujoco_actuators_states', received.append, 10
        )
        try:
            self.assertTrue(spin_until(self.node, lambda: bool(received), 10.0))
        finally:
            self.node.destroy_subscription(subscription)
        message = received[-1]
        # One entry per ros2_control joint, including the actuated joint.
        self.assertIn(ACTUATED_JOINT[system], message.name)
        self.assertEqual(len(message.effort), len(message.name))

    def test_no_other_node_subscribes_to_ground_truth(self) -> None:
        own = self.node.get_name()
        for topic in EVALUATOR_TOPICS:
            subscribers = {
                info.node_name for info in self.node.get_subscriptions_info_by_topic(topic)
            }
            self.assertLessEqual(subscribers, {own}, topic)

    def test_hardware_exports_nothing_about_the_object(self) -> None:
        client = self.node.create_client(
            ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces'
        )
        response = call_service(self.node, client, ListHardwareInterfaces.Request(), 10.0)
        assert isinstance(response, ListHardwareInterfaces.Response)
        names = [i.name for i in [*response.state_interfaces, *response.command_interfaces]]
        self.assertTrue(names)
        self.assertFalse([name for name in names if 'object' in name], names)

    def test_object_pose_is_published_and_consistent(self, system: str) -> None:
        grasp_height, closing_goal = SYSTEMS[system]
        self.assertTrue(spin_until(self.node, lambda: bool(self.odometry), 10.0))
        message = self.odometry[-1]
        self.assertEqual(message.child_frame_id, 'object')
        # Upstream fixes the frame name; the pose is in the MuJoCo world frame.
        self.assertEqual(message.header.frame_id, 'odom')
        start = message.pose.pose.position
        self.assertAlmostEqual(start.x, 0.0, delta=1e-3)
        self.assertAlmostEqual(start.y, 0.0, delta=1e-3)
        self.assertAlmostEqual(start.z, grasp_height, delta=1e-3)

        gripper = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper_controller/gripper_cmd'
        )
        outcome = send_gripper_command(self.node, gripper, closing_goal, 20.0)
        self.assertTrue(outcome.stalled)
        count = len(self.odometry)
        self.assertTrue(spin_until(self.node, lambda: len(self.odometry) > count, 5.0))
        held = self.odometry[-1].pose.pose.position
        # Centred: not pushed sideways. (The Robotiq pushes it down into the
        # pedestal by up to 3 mm; see docs/simulation/robotiq-2f85.md.)
        self.assertAlmostEqual(held.x, 0.0, delta=1e-3)
        self.assertAlmostEqual(held.y, 0.0, delta=1e-3)
        self.assertAlmostEqual(held.z, start.z, delta=3e-3)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

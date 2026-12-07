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
Integration test: the simulated Robotiq 2F-85 through ROS 2.

Launches system:=robotiq_2f85 headlessly and checks the published robot
description (joint states with the single measured driver angle, TF frames
that agree with the MuJoCo model in free motion) and gripper control through
parallel_gripper_controller.
"""

import math
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_simulation.ros_testing import (
    JointStateMonitor,
    send_gripper_command,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import mujoco
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
DRIVER = 'left_driver_joint'
GOAL_TIMEOUT = 20.0
FRAMES = [f'{side}_{part}' for side in ('left', 'right') for part in ('driver', 'follower', 'pad')]


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'robotiq_2f85'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRobotiqDescription(unittest.TestCase):
    """Joint states and TF of the simulated Robotiq 2F-85."""

    node: Node
    joints: JointStateMonitor
    tf_buffer: Buffer
    tf_listener: TransformListener
    gripper: ActionClient

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_robotiq_2f85')
        cls.joints = JointStateMonitor(cls.node)
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)
        cls.gripper = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper_controller/gripper_cmd'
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

    def _driver_at_rest(self) -> bool:
        before = self.joints.position(DRIVER)
        count = self.joints.count
        spin_until(self.node, lambda: self.joints.count >= count + 10, 2.0)
        after = self.joints.position(DRIVER)
        return before is not None and after is not None and abs(after - before) < 1e-8

    def test_joint_states_report_the_driver_only(self) -> None:
        self.assertTrue(spin_until(self.node, lambda: self.joints.latest is not None, 10.0))
        message = self.joints.latest
        assert message is not None
        self.assertEqual(list(message.name), [DRIVER])
        self.assertEqual(message.header.frame_id, 'base')
        position = self.joints.position(DRIVER)
        assert position is not None
        self.assertTrue(-1e-3 <= position <= 0.8 + 1e-3, position)
        self.assertTrue(all(math.isnan(v) for v in message.velocity))
        self.assertTrue(all(math.isnan(v) for v in message.effort))

    def test_tf_matches_mujoco_model_at_rest(self) -> None:
        model = mujoco.MjModel.from_xml_path(
            str(PACKAGE_SHARE / 'mjcf' / 'robotiq_2f85' / 'ros2_control_scene.xml')
        )
        data = mujoco.MjData(model)
        self.assertTrue(spin_until(self.node, self._driver_at_rest, 10.0))
        message = self.joints.latest
        assert message is not None
        stamp = Time.from_msg(message.header.stamp)
        # Free-motion MuJoCo state for this driver angle.
        data.ctrl[0] = message.position[0]
        for _ in range(1000):
            mujoco.mj_step(model, data)
        for frame in FRAMES:

            def available(frame: str = frame) -> bool:
                return bool(self.tf_buffer.can_transform('world', frame, stamp))

            self.assertTrue(spin_until(self.node, available, 10.0), frame)
            transform = self.tf_buffer.lookup_transform('world', frame, stamp)
            translation = transform.transform.translation
            for actual, expected in zip(
                (translation.x, translation.y, translation.z), data.body(frame).xpos, strict=True
            ):
                self.assertAlmostEqual(actual, expected, delta=2e-4, msg=frame)

    def test_gripper_moves_to_goals(self) -> None:
        for target in (0.4, 0.75, 0.0, 0.2):
            outcome = send_gripper_command(self.node, self.gripper, target, GOAL_TIMEOUT)
            self.assertTrue(outcome.accepted, target)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, target)
            self.assertTrue(outcome.reached_goal, target)
            self.assertFalse(outcome.stalled, target)
            self.assertTrue(spin_until(self.node, self._driver_at_rest, 10.0))
            position = self.joints.position(DRIVER)
            assert position is not None
            # Steady-state offset from the spring links: 0 to 0.005 rad.
            self.assertGreaterEqual(position - target, -1e-3, target)
            self.assertLess(position - target, 0.005, target)

    def test_full_close_without_object_stalls(self) -> None:
        # The pads meet at about 0.78 rad, before the 0.8 rad goal.
        outcome = send_gripper_command(self.node, self.gripper, 0.8, GOAL_TIMEOUT)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(outcome.stalled)
        self.assertFalse(outcome.reached_goal)
        assert outcome.position is not None
        self.assertAlmostEqual(outcome.position, 0.781, delta=0.01)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

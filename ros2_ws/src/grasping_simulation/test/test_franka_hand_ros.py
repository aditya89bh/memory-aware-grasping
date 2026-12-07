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
Integration test: the simulated Franka hand through ROS 2.

Launches system:=franka_hand headlessly and checks the published robot
description (joint states of both fingers, TF frames that agree with the
MuJoCo model) and gripper control through parallel_gripper_controller.
"""

from functools import partial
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
FINGERS = ('finger_joint1', 'finger_joint2')
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'
GOAL_TIMEOUT = 20.0


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'franka_hand'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestFrankaHandDescription(unittest.TestCase):
    """Joint states and TF of the simulated Franka hand."""

    node: Node
    joints: JointStateMonitor
    tf_buffer: Buffer
    tf_listener: TransformListener
    gripper: ActionClient

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_franka_hand')
        cls.joints = JointStateMonitor(cls.node)
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)
        cls.gripper = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, GRIPPER_ACTION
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
        # The spawner exits after activating the controllers; wait for it so
        # that the launch is not shut down while it is still exiting.
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def test_joint_states_report_both_fingers(self) -> None:
        self.assertTrue(spin_until(self.node, lambda: self.joints.latest is not None, 10.0))
        message = self.joints.latest
        assert message is not None
        self.assertEqual(list(message.name), list(FINGERS))
        self.assertEqual(message.header.frame_id, 'hand')
        for joint in FINGERS:
            position = self.joints.position(joint)
            assert position is not None
            self.assertTrue(-1e-4 <= position <= 0.04 + 1e-4, (joint, position))
        # Velocity and effort are not measured by the real hand.
        self.assertTrue(all(math.isnan(v) for v in message.velocity))
        self.assertTrue(all(math.isnan(v) for v in message.effort))

    def test_tf_matches_mujoco_model(self) -> None:
        model = mujoco.MjModel.from_xml_path(
            str(PACKAGE_SHARE / 'mjcf' / 'franka_hand' / 'ros2_control_scene.xml')
        )
        data = mujoco.MjData(model)
        self.assertTrue(spin_until(self.node, lambda: self.joints.latest is not None, 10.0))
        # robot_state_publisher throttles TF for moving joints, so a lookup
        # interpolates between samples while the fingers move. Compare once
        # the fingers are at rest, at the stamp of one joint-state message.
        self.assertTrue(spin_until(self.node, self._fingers_at_rest, 10.0))
        message = self.joints.latest
        assert message is not None
        stamp = Time.from_msg(message.header.stamp)
        data.qpos[:] = [message.position[list(message.name).index(j)] for j in FINGERS]
        mujoco.mj_kinematics(model, data)
        for frame in ('hand', 'left_finger', 'right_finger'):

            def available(frame: str = frame) -> bool:
                return bool(self.tf_buffer.can_transform('world', frame, stamp))

            self.assertTrue(spin_until(self.node, available, 10.0), frame)
            transform = self.tf_buffer.lookup_transform('world', frame, stamp)
            translation = transform.transform.translation
            for actual, expected in zip(
                (translation.x, translation.y, translation.z), data.body(frame).xpos, strict=True
            ):
                self.assertAlmostEqual(actual, expected, delta=1e-6, msg=frame)

    def _fingers_at_rest(self) -> bool:
        before = [self.joints.position(joint) for joint in FINGERS]
        count = self.joints.count
        spin_until(self.node, lambda: self.joints.count >= count + 10, 2.0)
        after = [self.joints.position(joint) for joint in FINGERS]
        return all(
            a is not None and b is not None and abs(a - b) < 1e-8
            for a, b in zip(before, after, strict=True)
        )

    def _fingers_at(self, target: float, tolerance: float) -> bool:
        positions = [self.joints.position(joint) for joint in FINGERS]
        return all(p is not None and abs(p - target) < tolerance for p in positions)

    def test_gripper_opens_and_closes(self) -> None:
        for target in (0.04, 0.0, 0.02):
            outcome = send_gripper_command(self.node, self.gripper, target, GOAL_TIMEOUT)
            self.assertTrue(outcome.accepted, target)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, target)
            self.assertTrue(outcome.reached_goal, target)
            self.assertFalse(outcome.stalled, target)
            assert outcome.position is not None
            self.assertAlmostEqual(outcome.position, target, delta=0.002)
            # Both measured finger positions follow (finger_joint2 is mimicked
            # through the MuJoCo equality constraint, not by the controller).
            at_target = partial(self._fingers_at, target, 0.002)
            self.assertTrue(spin_until(self.node, at_target, 5.0), target)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

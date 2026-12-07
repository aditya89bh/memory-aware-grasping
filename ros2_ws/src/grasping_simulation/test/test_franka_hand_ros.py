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
description: joint states of both fingers and TF frames that agree with the
MuJoCo model.
"""

import math
from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_simulation.ros_testing import (
    JointStateMonitor,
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
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
FINGERS = ('finger_joint1', 'finger_joint2')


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

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_franka_hand')
        cls.joints = JointStateMonitor(cls.node)
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)
        wait_for_active_controllers(cls.node, {'joint_state_broadcaster'}, timeout=60.0)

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
        positions = [self.joints.position(joint) for joint in FINGERS]
        data.qpos[:] = positions
        mujoco.mj_kinematics(model, data)
        for frame in ('hand', 'left_finger', 'right_finger'):

            def available(frame: str = frame) -> bool:
                return bool(self.tf_buffer.can_transform('world', frame, Time()))

            self.assertTrue(spin_until(self.node, available, 10.0), frame)
            translation = self.tf_buffer.lookup_transform(
                'world', frame, Time()
            ).transform.translation
            for actual, expected in zip(
                (translation.x, translation.y, translation.z), data.body(frame).xpos, strict=True
            ):
                self.assertAlmostEqual(actual, expected, delta=1e-4, msg=frame)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

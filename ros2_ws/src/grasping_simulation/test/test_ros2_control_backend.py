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
Integration test: ROS 2 <-> MuJoCo communication through ros2_control.

Launches the single-joint backend fixture headlessly and checks that a ROS 2
position command moves the MuJoCo joint, that the simulated clock is
published, and that joint states follow the observation contract: valid
names, positions and timestamps, and no simulator-only feedback.
"""

import itertools
import math
from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicJointState
from grasping_simulation.ros_testing import (
    JointStateMonitor,
    spin_until,
    wait_for_active_controllers,
)
import launch
from launch.substitutions import Command
import launch_ros.actions
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
CONTROLLERS = str(PACKAGE_SHARE / 'config' / 'fixtures' / 'slider_controllers.yaml')


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    description = ParameterValue(
        Command(['xacro ', str(PACKAGE_SHARE / 'urdf' / 'fixtures' / 'slider.urdf.xacro')]),
        value_type=str,
    )
    return launch.LaunchDescription(
        [
            launch_ros.actions.Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': description, 'use_sim_time': True}],
            ),
            launch_ros.actions.Node(
                package='mujoco_ros2_control',
                executable='ros2_control_node',
                parameters=[{'use_sim_time': True}, CONTROLLERS],
                output='screen',
            ),
            launch_ros.actions.Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    'position_controller',
                    '--param-file',
                    CONTROLLERS,
                ],
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRos2ControlBackend(unittest.TestCase):
    """Command and state round trip between ROS 2 and MuJoCo."""

    node: Node

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_ros2_control_backend')

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def test_position_command_moves_simulated_joint(self) -> None:
        wait_for_active_controllers(
            self.node, {'joint_state_broadcaster', 'position_controller'}, timeout=60.0
        )
        joints = JointStateMonitor(self.node)
        self.assertTrue(spin_until(self.node, lambda: joints.count > 0, timeout=10.0))
        initial = joints.position('slider_joint')
        assert initial is not None
        self.assertAlmostEqual(initial, 0.0, delta=1e-3)

        publisher = self.node.create_publisher(
            Float64MultiArray, '/position_controller/commands', 10
        )
        for target in (0.05, -0.03):

            def reached(target: float = target) -> bool:
                publisher.publish(Float64MultiArray(data=[target]))
                position = joints.position('slider_joint')
                return position is not None and abs(position - target) < 1e-3

            self.assertTrue(
                spin_until(self.node, reached, timeout=15.0),
                f'slider_joint did not reach {target}: {joints.position("slider_joint")}',
            )

    def test_simulation_drives_ros_clock(self) -> None:
        stamps: list[float] = []

        def on_clock(message: Clock) -> None:
            stamps.append(message.clock.sec + message.clock.nanosec * 1e-9)

        self.node.create_subscription(Clock, '/clock', on_clock, 10)
        self.assertTrue(spin_until(self.node, lambda: len(stamps) >= 20, timeout=15.0))
        self.assertGreater(stamps[-1], stamps[0])

    def test_joint_state_contract(self) -> None:
        wait_for_active_controllers(self.node, {'joint_state_broadcaster'}, timeout=60.0)
        messages: list[JointState] = []
        clock: list[float] = []

        def on_joint_state(message: JointState) -> None:
            messages.append(message)

        def on_clock(message: Clock) -> None:
            clock.append(message.clock.sec + message.clock.nanosec * 1e-9)

        self.node.create_subscription(JointState, '/joint_states', on_joint_state, 50)
        self.node.create_subscription(Clock, '/clock', on_clock, 50)
        self.assertTrue(spin_until(self.node, lambda: len(messages) >= 50, timeout=15.0))

        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in messages]
        for message in messages:
            self.assertEqual(list(message.name), ['slider_joint'])
            self.assertEqual(message.header.frame_id, 'world')
            self.assertTrue(math.isfinite(message.position[0]))
            # Velocity and effort are not exported as observations: they are
            # published as NaN (unavailable), never as zero or simulator data.
            self.assertTrue(math.isnan(message.velocity[0]))
            self.assertTrue(math.isnan(message.effort[0]))
        # Stamps come from the simulation clock and increase monotonically.
        self.assertTrue(all(b > a for a, b in itertools.pairwise(stamps)))
        self.assertGreater(stamps[0], 0.0)
        self.assertLessEqual(stamps[-1], max(clock) + 0.05)
        # 100 Hz controller_manager update rate, measured in simulation time.
        period = (stamps[-1] - stamps[0]) / (len(stamps) - 1)
        self.assertAlmostEqual(period, 0.01, delta=0.002)

    def test_dynamic_joint_states_expose_position_only(self) -> None:
        wait_for_active_controllers(self.node, {'joint_state_broadcaster'}, timeout=60.0)
        received: list[DynamicJointState] = []

        def on_message(message: DynamicJointState) -> None:
            received.append(message)

        self.node.create_subscription(DynamicJointState, '/dynamic_joint_states', on_message, 10)
        self.assertTrue(spin_until(self.node, lambda: bool(received), timeout=15.0))
        message = received[-1]
        self.assertEqual(list(message.joint_names), ['slider_joint'])
        self.assertEqual(list(message.interface_values[0].interface_names), ['position'])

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
The gripper command gateway forwards valid goals and blocks invalid ones.

Launches the simulated Franka hand (default actuation force_pid) with the
gateway. A valid goal moves the fingers through ``/gripper/command``, and its
speed limit changes the motion duration. Invalid goals are rejected, their
reasons are published on ``/gripper/command_rejections``, and the fingers do
not move. The full matrix of invalid and boundary commands for both grippers
is in test_command_rejection_ros.py.
"""

import json
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.ros_testing import send_command, wait_at_rest, wait_for_gateway_ready
from grasping_simulation.ros_testing import (
    JointStateMonitor,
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
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
JOINT = 'finger_joint1'
STILL = 1e-4  # m: largest finger displacement counted as "did not move"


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


class TestGateway(unittest.TestCase):
    """Goals through /gripper/command on the simulated Franka hand."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    rejections: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_gateway')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.rejections = []
        cls.node.create_subscription(String, '/gripper/command_rejections', cls._on_rejection, 10)
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )
        assert spin_until(cls.node, lambda: cls.joints.position(JOINT) is not None, 10.0)
        wait_for_gateway_ready(cls.node, timeout=30.0)

    @classmethod
    def _on_rejection(cls, message: String) -> None:
        cls.rejections.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _settle(self, seconds: float) -> None:
        spin_until(self.node, lambda: False, seconds)

    def _assert_rejected_without_motion(
        self, code: str, position: float | list[float], **kwargs: float
    ) -> None:
        before = wait_at_rest(self.node, self.joints, JOINT, STILL / 2)
        count = len(self.rejections)
        outcome = send_command(self.node, self.gateway, position, GOAL_TIMEOUT, **kwargs)
        self.assertFalse(outcome.accepted, position)
        self.assertTrue(spin_until(self.node, lambda: len(self.rejections) > count, 5.0))
        errors = self.rejections[-1]['errors']
        assert isinstance(errors, list)
        self.assertIn(code, [error['code'] for error in errors])
        # Watch the finger for longer than a full stroke takes (about 0.3 s).
        positions = []
        for _ in range(20):
            self._settle(0.05)
            positions.append(self.joints.position(JOINT))
        for position_now in positions:
            assert position_now is not None
            self.assertAlmostEqual(position_now, before, delta=STILL)

    def test_valid_goal_moves_the_fingers(self) -> None:
        for target in (0.01, 0.035):
            outcome = send_command(self.node, self.gateway, target, GOAL_TIMEOUT)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertTrue(outcome.reached_goal)
            self._settle(0.5)
            position = self.joints.position(JOINT)
            assert position is not None
            self.assertAlmostEqual(position, target, delta=1e-3)

    def test_invalid_goals_are_rejected_without_motion(self) -> None:
        self.assertTrue(send_command(self.node, self.gateway, 0.02, GOAL_TIMEOUT).reached_goal)
        self._assert_rejected_without_motion('not_finite', float('nan'))
        self._assert_rejected_without_motion('out_of_range', 0.06)
        self._assert_rejected_without_motion('out_of_range', -0.01)
        self._assert_rejected_without_motion('wrong_dimension', [0.01, 0.02])
        # Speed and effort are supported with the force-actuated hand (default
        # actuation), within their ranges.
        self._assert_rejected_without_motion('out_of_range', 0.01, velocity=0.5)
        self._assert_rejected_without_motion('out_of_range', 0.01, effort=150.0)

    def test_speed_changes_the_motion_duration(self) -> None:
        # Force-actuated hand (default actuation): speed limits the ramp.
        durations = {}
        for speed in (0.02, 0.1):
            self.assertTrue(send_command(self.node, self.gateway, 0.04, GOAL_TIMEOUT).reached_goal)
            wait_at_rest(self.node, self.joints, JOINT, STILL)
            start = time.monotonic()
            outcome = send_command(self.node, self.gateway, 0.0, GOAL_TIMEOUT, velocity=speed)
            durations[speed] = time.monotonic() - start
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertTrue(outcome.reached_goal)
        # Ramps of 2.0 s and 0.4 s in simulation time. The simulation never
        # runs faster than real time, so the slow ramp takes at least 1.8 s of
        # wall time; on a loaded host both take longer, so the fast one is
        # only compared with the slow one (test_speed_response_ros.py
        # measures in simulation time).
        self.assertGreater(durations[0.02], 1.8)
        self.assertGreater(durations[0.02], durations[0.1] + 1.0)

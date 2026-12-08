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
Effort response through the gripper command gateway, on both grippers.

Each gripper (default actuation force_pid) closes on ``cylinder_d50`` through
``/gripper/command`` at three effort limits. The test, acting as evaluator,
reads simulator ground truth that no application component subscribes to:

- the actuator force settles at the effort limit once the fingers rest on
  the object. ``/evaluator/mujoco_actuators_states`` reports the actuated
  joint's share of it: the tendon applies it with coefficient 0.5 to each of
  its two joints, so the published effort is half the actuator force
  (checked headless against MuJoCo's ``qfrc_actuator``);
- the object (``/evaluator/object_odometry``) is not displaced by more than
  2 mm;

and, from ``/joint_states`` as a client would, that the object stops the
fingers at the same place for every effort. Contact forces and retention
need the simulator itself and are validated headless
(grasping_simulation/test/test_effort_response.py).
"""

import math
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import load_limits
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_simulation.ros_testing import JointStateMonitor, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 30.0
OBJECT = 'cylinder_d50'
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}  # (open, closed)
# Three effort limits within config/grippers.yaml: N (Franka), N*m (Robotiq).
EFFORTS = {'franka_hand': (5.0, 20.0, 60.0), 'robotiq_2f85': (0.5, 2.5, 5.0)}
HOLD = 1.0  # s after the goal ends for the force to settle
# Tendon coefficient of the actuated joint: its published effort is this share
# of the actuator force (mjcf/*/..._force_ros2_control.xml, tendon "split").
JOINT_SHARE = 0.5


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'object': OBJECT}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestEffortResponse(unittest.TestCase):
    """Actuator force, finger position and object displacement per effort."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    actuators: list[JointState]
    odometry: list[Odometry]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_effort_response')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.actuators = []
        cls.odometry = []
        cls.node.create_subscription(
            JointState, '/evaluator/mujoco_actuators_states', cls.actuators.append, 10
        )
        cls.node.create_subscription(
            Odometry, '/evaluator/object_odometry', cls.odometry.append, 10
        )
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _object_position(self) -> tuple[float, float, float]:
        self.assertTrue(spin_until(self.node, lambda: bool(self.odometry), 5.0))
        position = self.odometry[-1].pose.pose.position
        return position.x, position.y, position.z

    def _actuator_force(self, joint: str) -> float:
        """Return the actuator force derived from the joint's published share."""
        count = len(self.actuators)
        self.assertTrue(spin_until(self.node, lambda: len(self.actuators) > count, 5.0))
        message = self.actuators[-1]
        return abs(float(message.effort[list(message.name).index(joint)])) / JOINT_SHARE

    def test_effort_limits_the_actuator_force(self, system: str) -> None:
        joint = load_limits()[system].joint
        opened, closed = STROKE[system]
        full = abs(closed - opened)
        rests = []
        for effort in EFFORTS[system]:
            opening = send_command(self.node, self.gateway, opened, GOAL_TIMEOUT)
            self.assertEqual(opening.status, GoalStatus.STATUS_SUCCEEDED)
            spin_until(self.node, lambda: False, 0.5)
            before = self._object_position()
            outcome = send_command(self.node, self.gateway, closed, GOAL_TIMEOUT, effort=effort)
            # The object stops the fingers: the goal stalls short of the target.
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, effort)
            self.assertTrue(outcome.stalled, effort)
            spin_until(self.node, lambda: False, HOLD)
            force = self._actuator_force(joint)
            rest = self.joints.position(joint)
            assert rest is not None
            moved = math.dist(before, self._object_position())
            print(
                f'{system} effort {effort}: actuator force {force:.3f}, '
                f'position {rest:.4f}, object moved {moved * 1000:.2f} mm'
            )
            self.assertAlmostEqual(force, effort, delta=0.05 * effort)
            self.assertGreater(abs(rest - closed), 0.3 * full)
            self.assertLess(moved, 2e-3)
            rests.append(rest)
        self.assertLess(max(rests) - min(rests), 0.03 * full)

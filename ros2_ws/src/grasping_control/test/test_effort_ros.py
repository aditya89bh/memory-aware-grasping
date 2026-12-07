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
Effort limits through the gripper command gateway (Franka hand, force_pid).

The launch is parametrised by ``effort_node``, the node whose PID output
clamp the gateway sets:

- ``/mujoco_ros2_control_node`` (the default): each goal's effort, or the
  configured default when a goal has none, becomes the clamp
  (``pid_gains.position.finger_joint1.u_clamp_max`` / ``u_clamp_min``), and
  the outcome reports the applied speed and effort;
- a node that does not exist: the effort limit cannot be applied, so the goal
  ends as ``execution_failed`` and the fingers do not move.

The measured effect of different efforts is validated separately
(docs/simulation/effort-control-design.md, Validation).
"""

import json
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.ros_testing import send_command, wait_at_rest, wait_for_gateway_ready
from grasping_simulation.ros_testing import call_service, JointStateMonitor, spin_until
import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

SIMULATION = Path(get_package_share_directory('grasping_simulation')) / 'launch'
GOAL_TIMEOUT = 20.0
JOINT = 'finger_joint1'
SIM_NODE = '/mujoco_ros2_control_node'
CLAMP = [f'pid_gains.position.{JOINT}.u_clamp_max', f'pid_gains.position.{JOINT}.u_clamp_min']
DEFAULT_EFFORT = 20.0  # config/grippers.yaml
DEFAULT_SPEED = 0.05
STILL = 1e-4  # m


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'effort_node', [SIM_NODE, '/no_such_node']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(effort_node: str) -> launch.LaunchDescription:
    # As gripper_control.launch.py, with the gateway's effort node set.
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(SIMULATION / 'simulation.launch.py'),
                launch_arguments={'system': 'franka_hand', 'actuation': 'force_pid'}.items(),
            ),
            launch_ros.actions.Node(
                package='grasping_control',
                executable='gripper_command_gateway',
                parameters=[
                    {
                        'gripper': 'franka_hand',
                        'backend': 'trajectory',
                        'effort_parameters_node': effort_node,
                        'use_sim_time': True,
                    }
                ],
                output='screen',
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestEffort(unittest.TestCase):
    """The effort limit is applied per goal, or the goal fails without motion."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    outcomes: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_effort')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.outcomes = []
        cls.node.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 10)
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_outcome(cls, message: String) -> None:
        cls.outcomes.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _clamp(self) -> list[float]:
        client = self.node.create_client(GetParameters, f'{SIM_NODE}/get_parameters')
        response = call_service(self.node, client, GetParameters.Request(names=CLAMP), 5.0)
        assert isinstance(response, GetParameters.Response)
        return [value.double_value for value in response.values]

    def _send(self, position: float, **inputs: float) -> tuple[int | None, dict[str, object]]:
        count = len(self.outcomes)
        result = send_command(self.node, self.gateway, position, GOAL_TIMEOUT, **inputs)
        self.assertTrue(spin_until(self.node, lambda: len(self.outcomes) > count, 5.0))
        return result.status, self.outcomes[count]

    def test_effort_sets_the_pid_clamp(self, effort_node: str) -> None:
        if effort_node != SIM_NODE:
            self.skipTest('needs the simulation node')
        for target, effort in ((0.04, 50.0), (0.02, 2.0), (0.03, 100.0)):
            status, report = self._send(target, effort=effort)
            self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, report)
            self.assertEqual(self._clamp(), [effort, -effort])
            self.assertEqual((report['speed'], report['effort']), (DEFAULT_SPEED, effort))
        # A goal without an effort applies the default; nothing carries over.
        status, report = self._send(0.04)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, report)
        self.assertEqual(self._clamp(), [DEFAULT_EFFORT, -DEFAULT_EFFORT])
        self.assertEqual((report['speed'], report['effort']), (DEFAULT_SPEED, DEFAULT_EFFORT))

    def test_unapplied_effort_fails_without_motion(self, effort_node: str) -> None:
        if effort_node == SIM_NODE:
            self.skipTest('needs a missing effort node')
        before = wait_at_rest(self.node, self.joints, JOINT, STILL / 2)
        for inputs in ({'effort': 50.0}, {}):
            status, report = self._send(0.0, **inputs)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED, report)
            self.assertEqual(report['outcome'], 'execution_failed')
            self.assertIn('effort limit not applied', str(report['detail']))
            spin_until(self.node, lambda: False, 0.5)
            position = self.joints.position(JOINT)
            assert position is not None
            self.assertLess(abs(position - before), STILL)

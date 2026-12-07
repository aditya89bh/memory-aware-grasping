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
Effort limits through the gripper command gateway (force_pid).

The launch is parametrised by ``system`` and ``effort_node``, the node whose
PID output clamp the gateway sets:

- ``/mujoco_ros2_control_node`` (the default), both grippers: each goal's
  effort, or the configured default when a goal has none, becomes the clamp
  (``pid_gains.position.<joint>.u_clamp_max`` / ``u_clamp_min``), and the
  outcome reports the applied speed and effort;
- a node that does not exist (Franka hand): the effort limit cannot be
  applied, so the goal ends as ``execution_failed`` and the fingers do not
  move.

The measured effect of different efforts is validated separately
(docs/simulation/effort-control-design.md, Validation).
"""

import json
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import GripperLimits, load_limits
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
SIM_NODE = '/mujoco_ros2_control_node'
STILL = {'franka_hand': 1e-4, 'robotiq_2f85': 1e-3}  # m or rad
# (target, effort) goals, in native units, within config/grippers.yaml.
GOALS = {
    'franka_hand': [(0.04, 50.0), (0.02, 2.0), (0.03, 100.0)],
    'robotiq_2f85': [(0.0, 2.5), (0.4, 0.5), (0.2, 5.0)],
}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, effort_node',
    [('franka_hand', SIM_NODE), ('franka_hand', '/no_such_node'), ('robotiq_2f85', SIM_NODE)],
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, effort_node: str) -> launch.LaunchDescription:
    # As gripper_control.launch.py, with the gateway's effort node set.
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(SIMULATION / 'simulation.launch.py'),
                launch_arguments={'system': system, 'actuation': 'force_pid'}.items(),
            ),
            launch_ros.actions.Node(
                package='grasping_control',
                executable='gripper_command_gateway',
                parameters=[
                    {
                        'gripper': system,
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


def _defaults(limits: GripperLimits) -> tuple[float, float]:
    """Return the configured default (speed, effort)."""
    assert limits.speed is not None and limits.effort is not None
    assert limits.speed.default is not None and limits.effort.default is not None
    return limits.speed.default, limits.effort.default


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

    def _clamp(self, joint: str) -> list[float]:
        names = [f'pid_gains.position.{joint}.{bound}' for bound in ('u_clamp_max', 'u_clamp_min')]
        client = self.node.create_client(GetParameters, f'{SIM_NODE}/get_parameters')
        response = call_service(self.node, client, GetParameters.Request(names=names), 5.0)
        assert isinstance(response, GetParameters.Response)
        return [value.double_value for value in response.values]

    def _send(self, position: float, **inputs: float) -> tuple[int | None, dict[str, object]]:
        count = len(self.outcomes)
        result = send_command(self.node, self.gateway, position, GOAL_TIMEOUT, **inputs)
        self.assertTrue(spin_until(self.node, lambda: len(self.outcomes) > count, 5.0))
        return result.status, self.outcomes[count]

    def test_effort_sets_the_pid_clamp(self, system: str, effort_node: str) -> None:
        if effort_node != SIM_NODE:
            self.skipTest('needs the simulation node')
        limits = load_limits()[system]
        speed, effort_default = _defaults(limits)
        for target, effort in GOALS[system]:
            status, report = self._send(target, effort=effort)
            self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, report)
            self.assertEqual(self._clamp(limits.joint), [effort, -effort])
            self.assertEqual((report['speed'], report['effort']), (speed, effort))
        # A goal without an effort applies the default; nothing carries over.
        status, report = self._send(GOALS[system][0][0])
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, report)
        self.assertEqual(self._clamp(limits.joint), [effort_default, -effort_default])
        self.assertEqual((report['speed'], report['effort']), (speed, effort_default))

    def test_unapplied_effort_fails_without_motion(self, system: str, effort_node: str) -> None:
        if effort_node == SIM_NODE:
            self.skipTest('needs a missing effort node')
        joint = load_limits()[system].joint
        before = wait_at_rest(self.node, self.joints, joint, STILL[system] / 2)
        for inputs in ({'effort': 50.0}, {}):
            status, report = self._send(0.0, **inputs)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED, report)
            self.assertEqual(report['outcome'], 'execution_failed')
            self.assertIn('effort limit not applied', str(report['detail']))
            spin_until(self.node, lambda: False, 0.5)
            position = self.joints.position(joint)
            assert position is not None
            self.assertLess(abs(position - before), STILL[system])

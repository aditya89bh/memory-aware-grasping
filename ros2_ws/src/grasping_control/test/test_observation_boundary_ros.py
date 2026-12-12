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
The observation boundary on the running ROS 2 graph.

With gripper_control.launch.py (both grippers, default actuation):

- the gateway subscribes only to policy-visible topics, its controller's
  action topics, and ``/clock`` and ``/parameter_events`` (which every node
  with sim time uses);
- no node except this test (acting as evaluator) subscribes to an
  evaluator topic;
- the evaluator topics exist and are published only by the simulator node;
- after a goal, the gateway's result carries no measured effort, and its
  outcome message carries only the documented fields.

This checks a convention (grasping_simulation.observations), not an access
control: any process on the graph could subscribe to evaluator topics.
"""

from collections.abc import Callable
import json
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_simulation import observations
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
from std_msgs.msg import String

CONTROL = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
GATEWAY = 'gripper_command_gateway'
INFRASTRUCTURE = {'/clock', '/parameter_events'}
TARGET = {'franka_hand': 0.03, 'robotiq_2f85': 0.3}
# The gateway's own bookkeeping: the commanded limits and (04B, C07) the
# effort adjustments it applied and the last limit it set. Settings, never
# measurements.
OUTCOME_KEYS = {
    'goal_id',
    'outcome',
    'detail',
    'duration',
    'speed',
    'effort',
    'adjustments',
    'final_effort',
}


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(CONTROL / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'object': 'cylinder_d50'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestObservationBoundary(unittest.TestCase):
    """Application nodes use only policy-visible observations."""

    node: Node
    received: dict[str, int]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_observation_boundary')
        cls.received = {}
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _subscribed_topics(self, node_name: str) -> set[str]:
        topics = self.node.get_subscriber_names_and_types_by_node(node_name, '/')
        return {name for name, _ in topics}

    def test_gateway_subscribes_only_to_policy_topics(self, system: str) -> None:
        topics = self._subscribed_topics(GATEWAY)
        self.assertTrue(topics, 'gateway subscriptions not discovered')
        allowed = set(observations.POLICY_TOPICS) | INFRASTRUCTURE
        controller = f'{observations.CONTROLLER_NAMESPACE}/'
        other = {t for t in topics - allowed if not t.startswith(controller)}
        self.assertEqual(other, set(), system)
        self.assertIn('/joint_states', topics, system)

    def test_no_application_node_subscribes_to_evaluator_topics(self, system: str) -> None:
        own = self.node.get_name()
        for name, namespace in self.node.get_node_names_and_namespaces():
            if name == own:
                continue
            topics = self.node.get_subscriber_names_and_types_by_node(name, namespace)
            evaluator = [t for t, _ in topics if observations.is_evaluator_topic(t)]
            self.assertEqual(evaluator, [], f'{namespace}{name} ({system})')

    def test_evaluator_topics_come_only_from_the_simulator(self, system: str) -> None:
        types = {'nav_msgs/msg/Odometry': Odometry, 'sensor_msgs/msg/JointState': JointState}
        for topic, (type_name, _) in observations.EVALUATOR_TOPICS.items():
            self.node.create_subscription(types[type_name], topic, self._counter(topic), 10)
        self._spin(2.0)
        for topic in observations.EVALUATOR_TOPICS:
            publishers = self.node.get_publishers_info_by_topic(topic)
            names = {info.node_name for info in publishers}
            self.assertEqual(names, {observations.SIMULATOR_NODE}, f'{topic} ({system})')
            self.assertGreater(self.received.get(topic, 0), 0, f'{topic} ({system})')
        # The unremapped name carries nothing.
        for source in observations.EVALUATOR_REMAPPINGS:
            self.assertEqual(self.node.get_publishers_info_by_topic(source), [], source)

    def _counter(self, topic: str) -> Callable[[object], None]:
        def count(_message: object) -> None:
            self.received[topic] = self.received.get(topic, 0) + 1

        return count

    def test_results_carry_no_ground_truth(self, system: str) -> None:
        outcomes: list[dict[str, object]] = []

        def on_outcome(message: String) -> None:
            outcomes.append(json.loads(message.data))

        self.node.create_subscription(String, '/gripper/command_outcomes', on_outcome, 10)
        gateway = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper/command'
        )
        outcome = send_command(self.node, gateway, TARGET[system], GOAL_TIMEOUT)
        self.assertTrue(outcome.accepted, system)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, system)
        # result.state.effort stays empty: no effort is measured on the policy path.
        self.assertIsNone(outcome.effort, system)
        self._spin(0.5)
        self.assertTrue(outcomes, system)
        self.assertLessEqual(set(outcomes[-1]), OUTCOME_KEYS, system)

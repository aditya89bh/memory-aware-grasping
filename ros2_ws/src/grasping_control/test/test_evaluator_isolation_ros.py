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
Evaluator isolation with a separate application domain (prototype).

gripper_control.launch.py with ``application_domain`` runs the simulation,
controllers and gateway in the test's domain (the simulation domain, where
evaluator data is published) and forwards the policy-visible topics, and
only those, to a second domain with domain_bridge. A node in the
application domain:

- sees only the policy topics: no evaluator topic, no low-level controller
  or simulator path, and no service of the simulation (the command path is
  not bridged);
- receives nothing when it subscribes to an evaluator topic, while the same
  subscription in the simulation domain receives data;
- receives the policy topics unchanged, including the gateway's outcomes.

Franka hand, force_pid, with cylinder_d50 (so object odometry is published).
"""

from pathlib import Path
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
import domain_coordinator
from grasping_control import boundary
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_simulation import observations
from grasping_simulation.ros_testing import spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'

# A second domain, reserved like the test's own (ament_cmake_ros) for the
# lifetime of this process, so that parallel tests cannot share it.
_RESERVATION = domain_coordinator.domain_id()
APPLICATION_DOMAIN = int(_RESERVATION.__enter__())

INFRASTRUCTURE = {'/parameter_events', '/rosout'}
LATCHED = QoSProfile(  # type: ignore[no-untyped-call]
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
HISTORY = QoSProfile(depth=1000)  # type: ignore[no-untyped-call]
QUEUE = QoSProfile(depth=10)  # type: ignore[no-untyped-call]


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    arguments = {
        'system': 'franka_hand',
        'actuation': 'force_pid',
        'object': 'cylinder_d50',
        'application_domain': str(APPLICATION_DOMAIN),
    }
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class Recorder:
    """Messages received on one topic."""

    def __init__(self) -> None:
        """Start with no messages."""
        self.messages: list[object] = []

    def __call__(self, message: object) -> None:
        self.messages.append(message)


class TestEvaluatorIsolation(unittest.TestCase):
    """The application domain carries the policy topics and nothing else."""

    node: Node  # simulation domain (the test acts as evaluator and client)
    application: Node  # application domain
    context: Context
    executor: SingleThreadedExecutor
    spinner: threading.Thread
    received: dict[tuple[str, str], Recorder]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_evaluator_isolation')
        cls.context = Context()
        rclpy.init(context=cls.context, domain_id=APPLICATION_DOMAIN)
        cls.application = rclpy.create_node('application_probe', context=cls.context)
        cls.received = {}
        subscriptions = [
            ('/evaluator/object_odometry', Odometry, qos_profile_sensor_data),
            ('/evaluator/mujoco_actuators_states', JointState, qos_profile_sensor_data),
            ('/joint_states', JointState, HISTORY),
            ('/clock', Clock, qos_profile_sensor_data),
            ('/robot_description', String, LATCHED),
            ('/tf_static', TFMessage, LATCHED),
            ('/gripper/command_outcomes', String, QUEUE),
        ]
        for domain, node in (('simulation', cls.node), ('application', cls.application)):
            for topic, message_type, qos in subscriptions:
                recorder = cls.received[(domain, topic)] = Recorder()
                node.create_subscription(message_type, topic, recorder, qos)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.application)
        cls.spinner = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spinner.start()
        wait_for_gateway_ready(cls.node, timeout=60.0)
        bridged = set(observations.POLICY_TOPICS)
        if not spin_until(cls.node, lambda: bridged <= cls._application_topics(), 30.0):
            raise TimeoutError(f'bridged topics missing: {bridged - cls._application_topics()}')

    @classmethod
    def tearDownClass(cls) -> None:
        cls.executor.shutdown()
        cls.spinner.join(timeout=5.0)
        cls.application.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown(context=cls.context)
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    @classmethod
    def _application_topics(cls) -> set[str]:
        """Topics in the application domain with an endpoint of another node."""
        probe = cls.application.get_name()
        topics = set()
        for name, _ in cls.application.get_topic_names_and_types():
            endpoints = [
                *cls.application.get_publishers_info_by_topic(name),
                *cls.application.get_subscriptions_info_by_topic(name),
            ]
            if any(endpoint.node_name != probe for endpoint in endpoints):
                topics.add(name)
        return topics

    def _messages(self, domain: str, topic: str) -> list[object]:
        return self.received[(domain, topic)].messages

    def test_application_domain_has_only_policy_topics(self) -> None:
        topics = self._application_topics()
        unexpected = topics - set(observations.POLICY_TOPICS) - INFRASTRUCTURE
        self.assertEqual(unexpected, set())
        self.assertFalse([topic for topic in topics if boundary.is_low_level(topic)])
        # Services: only the nodes' own parameter and logger services. No
        # gateway, controller, controller_manager or simulator service.
        own = {f'/{self.application.get_name()}', '/policy_bridge'}
        services = {name for name, _ in self.application.get_service_names_and_types()}
        foreign = {name for name in services if not any(name.startswith(n) for n in own)}
        self.assertEqual(foreign, set())
        # The data exists in the simulation domain.
        simulation_topics = {name for name, _ in self.node.get_topic_names_and_types()}
        self.assertLessEqual(set(observations.EVALUATOR_TOPICS), simulation_topics)

    def test_evaluator_data_does_not_reach_the_application_domain(self) -> None:
        spin_until(self.node, lambda: False, 3.0)
        for topic in observations.EVALUATOR_TOPICS:
            self.assertGreater(len(self._messages('simulation', topic)), 0, topic)
            self.assertEqual(len(self._messages('application', topic)), 0, topic)

    def test_policy_data_arrives_unchanged(self) -> None:
        spin_until(self.node, lambda: False, 3.0)
        for topic in ('/clock', '/robot_description', '/tf_static'):
            self.assertGreater(len(self._messages('application', topic)), 0, topic)
        description = self._messages('application', '/robot_description')[0]
        assert isinstance(description, String)
        self.assertIn('<robot', description.data)

        def by_stamp(domain: str) -> dict[tuple[int, int], tuple[float, ...]]:
            return {
                (m.header.stamp.sec, m.header.stamp.nanosec): tuple(m.position)
                for m in self._messages(domain, '/joint_states')
                if isinstance(m, JointState)
            }

        simulation, application = by_stamp('simulation'), by_stamp('application')
        # Compare the messages both received while both were subscribed.
        start = max(min(simulation), min(application))
        expected = {stamp: value for stamp, value in simulation.items() if stamp >= start}
        missing = [stamp for stamp in expected if stamp not in application]
        self.assertLessEqual(len(missing), 0.01 * len(expected), len(missing))
        for stamp, value in expected.items():
            if stamp in application:
                self.assertEqual(application[stamp], value)

    def test_command_outcome_is_forwarded(self) -> None:
        client = ActionClient(  # type: ignore[no-untyped-call]
            self.node, ParallelGripperCommand, '/gripper/command'
        )
        before = len(self._messages('application', '/gripper/command_outcomes'))
        outcome = send_command(self.node, client, 0.03, timeout=30.0)
        self.assertTrue(outcome.accepted)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if len(self._messages('application', '/gripper/command_outcomes')) > before:
                break
            spin_until(self.node, lambda: False, 0.1)
        outcomes = self._messages('application', '/gripper/command_outcomes')[before:]
        self.assertEqual(len(outcomes), 1)
        latest = self._messages('application', '/joint_states')[-1]
        assert isinstance(latest, JointState)
        self.assertAlmostEqual(latest.position[0], 0.03, delta=0.003)

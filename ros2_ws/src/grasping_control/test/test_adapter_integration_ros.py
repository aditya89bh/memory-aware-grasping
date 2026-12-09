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
The gripper adapters on the running ROS 2 simulation.

With gripper_control.launch.py (Franka hand with force_pid and the
trajectory backend; Robotiq with the servo and the parallel_gripper
backend), an application node that uses only an adapter:

- commands an aperture through the gateway and observes it back from
  /joint_states;
- never sends a command the adapter rejects, and nothing moves; a command
  sent past the adapter is still rejected by the gateway;
- has a goal cancelled, and one ended by the gateway's execution deadline;
- uses only /gripper/command, /joint_states and /clock: no evaluator data.
"""

import itertools
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from grasping_control.adapters.common import (
    CommandRejectedError,
    GripperAdapter,
    JointSample,
    NativeCommand,
)
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.gateway_client import GatewayClient
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import load_capabilities
from grasping_control.ros_testing import wait_for_gateway_ready
from grasping_simulation import observations
from grasping_simulation.ros_testing import call_service, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

RUNS = itertools.count()
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]
LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
BACKEND = {'force_pid': 'trajectory', 'servo': 'parallel_gripper'}
# Aperture tolerance after a goal: measured (Franka) or estimated (Robotiq).
TOLERANCE = {'franka_hand': 0.004, 'robotiq_2f85': 0.004}  # m
OPEN = {'franka_hand': 0.08, 'robotiq_2f85': 0.085}  # m
CANCEL_ATTEMPTS = 3


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, actuation', [('franka_hand', 'force_pid'), ('robotiq_2f85', 'servo')]
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, actuation: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'actuation': actuation}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestAdapterIntegration(unittest.TestCase):
    """An application node commanding and observing through an adapter."""

    evaluator: Node  # the test's own node: readiness, parameters
    application: Node  # the adapter's node
    gateway: GatewayClient
    latest: dict[str, JointSample]  # the last joint state, under 'sample'

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.evaluator = rclpy.create_node('test_adapter_integration')
        # A new name per launch: the graph may still list the previous
        # configuration's node under the old name.
        cls.application = rclpy.create_node(
            f'adapter_application_{next(RUNS)}',
            parameter_overrides=[SIM_TIME],
        )
        cls.gateway = GatewayClient(cls.application)
        cls.latest = {}
        cls.application.create_subscription(JointState, '/joint_states', cls._on_joints, 10)
        wait_for_gateway_ready(cls.evaluator, timeout=60.0)
        assert cls.gateway.wait_for_gateway(10.0)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.application.destroy_node()  # type: ignore[no-untyped-call]
        cls.evaluator.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    @classmethod
    def _on_joints(cls, message: JointState) -> None:
        cls.latest['sample'] = JointSample.from_message(message)

    def _adapter(self, system: str, actuation: str) -> GripperAdapter:
        profile = load_capabilities().get(system, BACKEND[actuation])
        if system == 'franka_hand':
            return FrankaHandAdapter(profile)
        return RobotiqAdapter.with_calibration(profile)

    def _now(self) -> float:
        return float(self.application.get_clock().now().nanoseconds) * 1e-9

    def _aperture(self, adapter: GripperAdapter) -> float:
        self.latest.clear()
        spin_until(self.application, lambda: 'sample' in self.latest, 5.0)
        reading = adapter.observe(self.latest.get('sample'), self._now())['aperture']
        self.assertTrue(reading.current, reading)
        assert reading.value is not None
        return reading.value

    def _start(self, command: NativeCommand) -> object:
        wait_for_gateway_ready(self.evaluator, timeout=30.0)
        future = self.gateway.send(command)
        self.assertTrue(spin_until(self.application, future.done, 10.0))
        handle = future.result()  # type: ignore[no-untyped-call]
        self.assertTrue(handle.accepted)
        return handle

    def _finish(self, handle: object, timeout: float = 30.0) -> int:
        future = handle.get_result_async()  # type: ignore[attr-defined]
        self.assertTrue(spin_until(self.application, future.done, timeout))
        return int(future.result().status)

    def _run(self, command: NativeCommand) -> int:
        return self._finish(self._start(command))

    def _set_timeout(self, value: float) -> None:
        client = self.evaluator.create_client(
            SetParameters, '/gripper_command_gateway/set_parameters'
        )
        parameter = Parameter('execution_timeout', value=value)  # type: ignore[no-untyped-call]
        message = parameter.to_parameter_msg()  # type: ignore[no-untyped-call]
        request = SetParameters.Request(parameters=[message])
        response = call_service(self.evaluator, client, request, 5.0)
        assert isinstance(response, SetParameters.Response)
        self.assertTrue(response.results[0].successful)

    def _open(self, adapter: GripperAdapter, system: str) -> None:
        self._run(adapter.command(OPEN[system]))  # type: ignore[attr-defined]

    def test_an_aperture_is_executed_and_observed(self, system: str, actuation: str) -> None:
        adapter = self._adapter(system, actuation)
        self._open(adapter, system)
        for aperture in (0.06, 0.03):
            status = self._run(adapter.command(aperture))  # type: ignore[attr-defined]
            self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, aperture)
            spin_until(self.application, lambda: False, 0.5)
            self.assertAlmostEqual(
                self._aperture(adapter), aperture, delta=TOLERANCE[system], msg=aperture
            )

    def test_rejected_commands_cause_no_motion(self, system: str, actuation: str) -> None:
        adapter = self._adapter(system, actuation)
        self._open(adapter, system)
        spin_until(self.application, lambda: False, 0.5)
        before = self._aperture(adapter)
        with self.assertRaises(CommandRejectedError):
            adapter.command(0.2)  # type: ignore[attr-defined]
        # Past the adapter, the gateway rejects the same command itself.
        position = adapter.limits.position.high + 0.1
        future = self.gateway.send(NativeCommand(adapter.joint, position))
        self.assertTrue(spin_until(self.application, future.done, 10.0))
        self.assertFalse(future.result().accepted)  # type: ignore[no-untyped-call]
        spin_until(self.application, lambda: False, 1.0)
        self.assertAlmostEqual(self._aperture(adapter), before, delta=0.001)

    def test_cancellation(self, system: str, actuation: str) -> None:
        adapter = self._adapter(system, actuation)
        slow = {'aperture_speed': 0.02} if system == 'franka_hand' else {}
        # The Robotiq has no speed input; its stroke takes about 0.3 s. On a
        # loaded host the cancellation can arrive after the goal has ended.
        # The gateway then refuses it (nothing to cancel) and the attempt
        # says nothing about cancellation, so it is repeated. A cancellation
        # the gateway accepted must end the goal as canceled.
        for attempt in range(CANCEL_ATTEMPTS):
            self._open(adapter, system)
            handle = self._start(adapter.command(0.0, **slow))  # type: ignore[attr-defined]
            spin_until(self.application, lambda: False, 0.1)
            cancel = handle.cancel_goal_async()  # type: ignore[attr-defined]
            self.assertTrue(spin_until(self.application, cancel.done, 5.0))
            status = self._finish(handle)
            if cancel.result().goals_canceling:
                self.assertEqual(status, GoalStatus.STATUS_CANCELED)
                return
            print(f'{system} ({actuation}): attempt {attempt}: the goal had ended first')
            self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED)
        self.fail(f'no cancellation arrived during the motion in {CANCEL_ATTEMPTS} attempts')

    def test_execution_deadline(self, system: str, actuation: str) -> None:
        adapter = self._adapter(system, actuation)
        self._open(adapter, system)
        self._set_timeout(0.05)
        try:
            status = self._run(adapter.command(0.0))  # type: ignore[attr-defined]
        finally:
            self._set_timeout(10.0)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)

    def _endpoints(self) -> tuple[set[str], set[str]]:
        name, namespace = self.application.get_name(), self.application.get_namespace()
        graph = self.application
        subscribed = {t for t, _ in graph.get_subscriber_names_and_types_by_node(name, namespace)}
        clients = {s for s, _ in graph.get_client_names_and_types_by_node(name, namespace)}
        return subscribed, clients

    def test_the_application_uses_no_evaluator_data(self, system: str, actuation: str) -> None:
        # Wait until the graph shows the node's subscriptions.
        spin_until(self.application, lambda: '/joint_states' in self._endpoints()[0], 10.0)
        subscribed, clients = self._endpoints()
        action = '/gripper/command/_action/'
        topics = {t for t in subscribed if not t.startswith(action)}
        self.assertIn('/joint_states', topics)
        self.assertLessEqual(topics, {'/joint_states', '/clock', '/parameter_events'})
        self.assertFalse([t for t in subscribed if observations.is_evaluator_topic(t)])
        self.assertEqual(
            {c for c in clients if '/_action/' in c},
            {f'{action}send_goal', f'{action}cancel_goal', f'{action}get_result'},
        )

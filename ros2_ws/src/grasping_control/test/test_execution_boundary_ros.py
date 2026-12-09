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
The command execution boundary on the running graph.

With gripper_control.launch.py (Franka hand with force_pid and the
trajectory backend; Robotiq with the servo and the parallel_gripper
backend):

- no node except the gateway is a client of a low-level controller,
  controller_manager or simulator-parameter service or action, or publishes
  on a low-level topic (grasping_control.boundary);
- the gateway's start-up parameters are read-only, so a running gateway
  cannot be redirected; its timeouts remain settable.

The low-level paths stay reachable by other ROS 2 processes: this checks
the project's own components, it is not access control.
"""

from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_control import boundary
from grasping_control.ros_testing import wait_for_gateway_ready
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

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'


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


class TestExecutionBoundary(unittest.TestCase):
    """Only the gateway uses low-level paths; its configuration is fixed."""

    node: Node

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_execution_boundary')
        wait_for_gateway_ready(cls.node, timeout=60.0)
        spin_until(cls.node, lambda: False, 1.0)  # spawners have exited

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _low_level_use(self, name: str, namespace: str) -> list[str]:
        clients = self.node.get_client_names_and_types_by_node(name, namespace)
        publishers = self.node.get_publisher_names_and_types_by_node(name, namespace)
        # Action servers publish their own feedback and status: only
        # service clients (including action goal and cancel requests) and
        # publishers outside an action count as use.
        return [
            used
            for used, _ in [
                *clients,
                *((topic, types) for topic, types in publishers if '/_action/' not in topic),
            ]
            if boundary.is_low_level(used)
        ]

    def test_only_the_gateway_uses_low_level_paths(self, system: str, actuation: str) -> None:
        own = self.node.get_name()
        gateway_uses: list[str] = []
        for name, namespace in self.node.get_node_names_and_namespaces():
            if name == own:
                continue
            used = self._low_level_use(name, namespace)
            if name == boundary.GATEWAY_NODE:
                gateway_uses = used
            else:
                self.assertEqual(used, [], f'{namespace}{name} ({system}, {actuation})')
        # The gateway does use its controller's action (sanity check that
        # the graph query sees action clients at all).
        self.assertTrue(any('/_action/send_goal' in used for used in gateway_uses), gateway_uses)

    def _set(self, parameter: Parameter) -> bool:
        client = self.node.create_client(SetParameters, f'/{boundary.GATEWAY_NODE}/set_parameters')
        message = parameter.to_parameter_msg()  # type: ignore[no-untyped-call]
        response = call_service(
            self.node, client, SetParameters.Request(parameters=[message]), 5.0
        )
        assert isinstance(response, SetParameters.Response)
        return bool(response.results[0].successful)

    def test_startup_parameters_are_read_only(self, system: str, actuation: str) -> None:
        for name in boundary.STARTUP_PARAMETERS:
            value: str | float = 5.0 if name.endswith('timeout') else '/elsewhere'
            parameter = Parameter(name, value=value)  # type: ignore[no-untyped-call]
            self.assertFalse(self._set(parameter), name)
        timeout = Parameter('execution_timeout', value=10.0)  # type: ignore[no-untyped-call]
        self.assertTrue(self._set(timeout))
        wait_for_gateway_ready(self.node, timeout=10.0)

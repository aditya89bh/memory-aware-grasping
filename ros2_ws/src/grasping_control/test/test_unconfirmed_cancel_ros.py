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
A cancellation the controller never confirms ends the goal after cancel_timeout.

parallel_gripper_controller 4.43.1 can accept a cancellation and leave its
goal without a result: when its own success or stall check sets the result
just before the cancellation arrives, realtime_tools refuses to succeed a
goal that is being cancelled, and the cancellation is ignored (seen in CI
in test_hold_ros, cancelling during a loaded grasp). The gateway then waited
for the whole execution deadline.

Here a stand-in controller (``/gripper_controller/gripper_cmd`` and
``/controller_manager/list_controllers``) accepts every cancellation and
never ends the goal. The gateway goal must end as ``execution_failed``
with the unconfirmed-cancellation detail, about ``cancel_timeout`` after
the client's cancellation, well before the execution deadline.
"""

import json
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from grasping_control.gateway import CANCEL_NOT_CONFIRMED
from grasping_control.ros_testing import wait_for_gateway_ready
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.action.server import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

CANCEL_TIMEOUT = 2.0  # s, the gateway's default
EXECUTION_TIMEOUT = 10.0  # s, the gateway's default


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch_ros.actions.Node(
                package='grasping_control',
                executable='gripper_command_gateway',
                parameters=[{'gripper': 'robotiq_2f85', 'backend': 'parallel_gripper'}],
                output='screen',
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class StandInController(Node):
    """Accepts goals and cancellations; never ends a goal."""

    def __init__(self) -> None:
        """Offer the controller's action, status service and joint state."""
        super().__init__('stand_in_controller')
        group = ReentrantCallbackGroup()
        self.released = threading.Event()
        self.cancellations = 0
        ActionServer(  # type: ignore[no-untyped-call]
            self,
            ParallelGripperCommand,
            '/gripper_controller/gripper_cmd',
            execute_callback=self._execute,
            cancel_callback=self._cancel,
            callback_group=group,
        )
        self.create_service(
            ListControllers,
            '/controller_manager/list_controllers',
            self._list,
            callback_group=group,
        )
        self._joints = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.05, self._publish_joints, callback_group=group)

    def _execute(self, goal_handle: object) -> ParallelGripperCommand.Result:
        # Never ends while the test runs (as the controller in the race).
        self.released.wait()
        goal_handle.abort()  # type: ignore[attr-defined]
        return ParallelGripperCommand.Result()

    def _cancel(self, _goal_handle: object) -> CancelResponse:
        self.cancellations += 1
        return CancelResponse.ACCEPT

    def _list(
        self, _request: ListControllers.Request, response: ListControllers.Response
    ) -> ListControllers.Response:
        response.controller = [ControllerState(name='gripper_controller', state='active')]
        return response

    def _publish_joints(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = ['left_driver_joint']
        message.position = [0.3]
        self._joints.publish(message)


class TestUnconfirmedCancel(unittest.TestCase):
    """The gateway bounds the wait for a cancellation's confirmation."""

    def test_unconfirmed_cancellation_ends_after_cancel_timeout(self) -> None:
        rclpy.init()
        controller = StandInController()
        executor = MultiThreadedExecutor()
        executor.add_node(controller)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        client_node = rclpy.create_node('unconfirmed_cancel_client')
        outcomes: list[dict[str, object]] = []

        def on_outcome(message: String) -> None:
            outcomes.append(json.loads(message.data))

        client_node.create_subscription(String, '/gripper/command_outcomes', on_outcome, 10)
        try:
            wait_for_gateway_ready(client_node, timeout=30.0)
            gateway = ActionClient(  # type: ignore[no-untyped-call]
                client_node, ParallelGripperCommand, '/gripper/command'
            )
            available = gateway.wait_for_server(timeout_sec=10.0)  # type: ignore[no-untyped-call]
            self.assertTrue(available)
            goal = ParallelGripperCommand.Goal()
            goal.command.name = ['left_driver_joint']
            goal.command.position = [0.5]
            sent = gateway.send_goal_async(goal)  # type: ignore[no-untyped-call]
            rclpy.spin_until_future_complete(client_node, sent, timeout_sec=10.0)
            handle = sent.result()
            self.assertTrue(handle.accepted)
            time.sleep(0.5)
            cancelled = time.monotonic()
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(client_node, cancel, timeout_sec=5.0)
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(
                client_node, result, timeout_sec=EXECUTION_TIMEOUT + 5.0
            )
            elapsed = time.monotonic() - cancelled
            self.assertTrue(result.done(), 'the gateway goal did not end')
            self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
            self.assertGreater(controller.cancellations, 0)
            self.assertGreaterEqual(elapsed, CANCEL_TIMEOUT - 0.1)
            self.assertLess(elapsed, EXECUTION_TIMEOUT / 2)
            end = time.monotonic() + 5.0
            while not outcomes and time.monotonic() < end:
                rclpy.spin_once(client_node, timeout_sec=0.1)
            self.assertTrue(outcomes)
            self.assertEqual(outcomes[-1]['outcome'], 'execution_failed')
            self.assertEqual(outcomes[-1]['detail'], CANCEL_NOT_CONFIRMED)
            print(f'unconfirmed cancellation ended the goal after {elapsed:.2f} s')
        finally:
            controller.released.set()
            executor.shutdown(timeout_sec=2.0)
            client_node.destroy_node()  # type: ignore[no-untyped-call]
            controller.destroy_node()  # type: ignore[no-untyped-call]
            rclpy.shutdown()

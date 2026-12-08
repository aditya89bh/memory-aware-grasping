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
The gateway detects an inactive controller and stale joint states.

Launches the simulated Franka hand with the gateway, then deactivates the
gripper controller and the joint state broadcaster through controller_manager.
While either is inactive, ``/gripper/ready`` reports the reason and goals are
rejected as ``not ready`` without moving the fingers. After reactivation the
gripper accepts goals again.
"""

from functools import partial
import json
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import SwitchController
from grasping_simulation.ros_testing import (
    call_service,
    JointStateMonitor,
    send_gripper_command,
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
from rclpy.client import Client
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
JOINT = 'finger_joint1'
# Polling period 0.2 s plus the 2.0 s status / 1.0 s joint state timeouts,
# with margin for loaded machines.
DETECTION_TIMEOUT = 5.0


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                # Readiness does not depend on the actuation. With force_pid a
                # deactivated controller leaves the last actuator force applied
                # (control-hardening.md), which would mask the no-motion check.
                launch_arguments={'system': 'franka_hand', 'actuation': 'servo'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestReadiness(unittest.TestCase):
    """Readiness reporting and goal rejection while controllers are inactive."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    ready: Client
    switch: Client
    rejections: list[dict[str, object]]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_readiness')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.rejections = []
        cls.node.create_subscription(String, '/gripper/command_rejections', cls._on_rejection, 10)
        cls.ready = cls.node.create_client(Trigger, '/gripper/ready')
        cls.switch = cls.node.create_client(
            SwitchController, '/controller_manager/switch_controller'
        )
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'gripper_controller'}, timeout=60.0
        )

    @classmethod
    def _on_rejection(cls, message: String) -> None:
        cls.rejections.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _readiness(self) -> Trigger.Response:
        response = call_service(self.node, self.ready, Trigger.Request(), 5.0)
        assert isinstance(response, Trigger.Response)
        return response

    def _ready_state_is(self, ready: bool, code: str = '') -> bool:
        response = self._readiness()
        return bool(response.success) == ready and code in response.message

    def _wait_ready(self, ready: bool, code: str = '') -> None:
        deadline = time.monotonic() + DETECTION_TIMEOUT
        while time.monotonic() < deadline:
            if self._ready_state_is(ready, code):
                return
            spin_until(self.node, lambda: False, 0.1)
        self.fail(f'readiness did not become {ready} ({code}): {self._readiness().message}')

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
        )
        response = call_service(self.node, self.switch, request, 10.0)
        assert isinstance(response, SwitchController.Response)
        self.assertTrue(response.ok)

    def _assert_rejected_not_ready(self, code: str, target: float) -> None:
        # Deactivating the controller leaves a small transient (about 0.3 mm
        # measured); let it settle so that only the goal's effect is measured.
        spin_until(self.node, lambda: False, 1.0)
        count = len(self.rejections)
        before = self.joints.position(JOINT)
        outcome = send_gripper_command(self.node, self.gateway, target, GOAL_TIMEOUT)
        self.assertFalse(outcome.accepted)
        self.assertTrue(spin_until(self.node, partial(self._rejected_after, count), 5.0))
        rejection = self.rejections[-1]
        self.assertEqual(rejection['reason'], 'not ready')
        errors = rejection['errors']
        assert isinstance(errors, list)
        self.assertIn(code, [error['code'] for error in errors])
        spin_until(self.node, lambda: False, 1.0)
        after = self.joints.position(JOINT)
        # Without the joint state broadcaster no new positions arrive, so
        # motion is only checked while joint states are published.
        if code != 'joint_states_stale':
            assert before is not None and after is not None
            self.assertAlmostEqual(after, before, delta=1e-4)

    def _rejected_after(self, count: int) -> bool:
        return len(self.rejections) > count

    def test_inactive_controller_is_detected(self) -> None:
        self._wait_ready(True)
        self.assertTrue(
            send_gripper_command(self.node, self.gateway, 0.03, GOAL_TIMEOUT).reached_goal
        )
        self._switch([], ['gripper_controller'])
        try:
            self._wait_ready(False, 'controller_inactive')
            self._assert_rejected_not_ready('controller_inactive', 0.01)
        finally:
            self._switch(['gripper_controller'], [])
        self._wait_ready(True)
        outcome = send_gripper_command(self.node, self.gateway, 0.01, GOAL_TIMEOUT)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(outcome.reached_goal)

    def test_stale_joint_states_are_detected(self) -> None:
        self._wait_ready(True)
        self._switch([], ['joint_state_broadcaster'])
        try:
            self._wait_ready(False, 'joint_states_stale')
            self._assert_rejected_not_ready('joint_states_stale', 0.02)
        finally:
            self._switch(['joint_state_broadcaster'], [])
        self._wait_ready(True)
        self.assertTrue(
            send_gripper_command(self.node, self.gateway, 0.02, GOAL_TIMEOUT).reached_goal
        )

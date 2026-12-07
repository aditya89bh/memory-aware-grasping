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
ROS 2 integration of both simulated grippers behind one client interface.

The same tests run against the Franka hand and the Robotiq 2F-85: the shared
interface (controller names, action, joint states), invalid commands
(wrong number of positions, out-of-range and non-finite positions),
cancellation, client-side timeouts and goals sent while the gripper
controller is inactive. Findings are recorded in
docs/simulation/integration.md.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import SwitchController
from grasping_simulation.ros_testing import (
    call_service,
    GripperCommandOutcome,
    JointStateMonitor,
    send_gripper_command,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.action.graph import get_action_names_and_types
from rclpy.node import Node
from sensor_msgs.msg import JointState

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'
CONTROLLERS = {'joint_state_broadcaster', 'gripper_controller'}
GOAL_TIMEOUT = 20.0


@dataclass(frozen=True)
class Gripper:
    """What the tests need to know about a simulated gripper."""

    joint: str  # actuated joint, the action's position coordinate
    opened: float
    closed: float  # commanded fully closed (may stall where the fingers meet)
    lower: float  # command range
    upper: float
    tolerance: float  # controller goal_tolerance
    ctrl_zero: float  # where the gripper goes when MuJoCo zeroes its ctrl


GRIPPERS = {
    'franka_hand': Gripper('finger_joint1', 0.04, 0.0, 0.0, 0.04, 0.002, ctrl_zero=0.0),
    'robotiq_2f85': Gripper('left_driver_joint', 0.0, 0.8, 0.0, 0.8, 0.01, ctrl_zero=0.0),
}


@pytest.mark.launch_test
@launch_testing.parametrize('system', sorted(GRIPPERS))  # type: ignore[untyped-decorator]
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': system}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMultiGripperIntegration(unittest.TestCase):
    """One client interface, two grippers."""

    node: Node
    client: ActionClient
    joints: JointStateMonitor

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_multi_gripper_integration')
        cls.client = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, GRIPPER_ACTION
        )
        cls.joints = JointStateMonitor(cls.node)
        wait_for_active_controllers(cls.node, CONTROLLERS, timeout=60.0)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    def _command(self, position: float | list[float]) -> GripperCommandOutcome:
        return send_gripper_command(self.node, self.client, position, GOAL_TIMEOUT)

    def _position(self, gripper: Gripper) -> float:
        self.assertTrue(
            spin_until(self.node, lambda: self.joints.position(gripper.joint) is not None, 10.0)
        )
        position = self.joints.position(gripper.joint)
        assert position is not None
        return position

    def _settled_position(self, gripper: Gripper) -> float:
        """Wait until the gripper is at rest; return its position."""
        previous = self._position(gripper)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            spin_until(self.node, lambda: False, 0.3)
            current = self._position(gripper)
            if abs(current - previous) < 1e-4:
                return current
            previous = current
        self.fail('gripper did not come to rest')

    def _reset_open(self, gripper: Gripper) -> None:
        self.assertTrue(self._command(gripper.opened).reached_goal)

    def test_shared_interface(self, system: str) -> None:
        gripper = GRIPPERS[system]
        self.assertTrue(
            self.client.wait_for_server(timeout_sec=10.0)  # type: ignore[no-untyped-call]
        )
        names_and_types = dict(get_action_names_and_types(self.node))
        self.assertEqual(
            names_and_types.get(GRIPPER_ACTION), ['control_msgs/action/ParallelGripperCommand']
        )
        self._position(gripper)
        assert self.joints.latest is not None
        self.assertIn(gripper.joint, self.joints.latest.name)

    def test_wrong_number_of_positions_is_rejected(self, system: str) -> None:
        gripper = GRIPPERS[system]
        for position in ([], [gripper.opened, gripper.closed]):
            self.assertFalse(self._command(position).accepted, position)

    def test_out_of_range_goals_stall_within_the_range(self, system: str) -> None:
        gripper = GRIPPERS[system]
        span = gripper.upper - gripper.lower
        for goal in (gripper.upper + 0.5 * span, gripper.lower - 0.5 * span):
            outcome = self._command(goal)
            self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED, goal)
            self.assertTrue(outcome.stalled, goal)
            self.assertFalse(outcome.reached_goal, goal)
            assert outcome.position is not None
            margin = 0.02 * span
            self.assertTrue(
                gripper.lower - margin <= outcome.position <= gripper.upper + margin, outcome
            )
        self._reset_open(gripper)

    def test_non_finite_goals_are_not_rejected(self, system: str) -> None:
        # The controller forwards NaN unchanged; MuJoCo reports a bad control
        # and zeroes it, so the gripper moves to its ctrl-zero position.
        # +inf is clamped to the top of the control range. Neither is
        # rejected: clients must validate goals themselves.
        gripper = GRIPPERS[system]
        start = gripper.upper if gripper.ctrl_zero == gripper.lower else gripper.lower
        self.assertTrue(self._command(start).accepted)
        outcome = self._command(math.nan)
        self.assertTrue(outcome.accepted)
        self.assertEqual(outcome.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertFalse(outcome.reached_goal)
        self.assertTrue(outcome.stalled)
        self.assertAlmostEqual(self._settled_position(gripper), gripper.ctrl_zero, delta=0.01)
        outcome = self._command(math.inf)
        self.assertTrue(outcome.stalled)
        self.assertFalse(outcome.reached_goal)
        span = gripper.upper - gripper.lower
        self.assertGreater(self._settled_position(gripper), gripper.upper - 0.05 * span)
        # The simulation keeps working afterwards.
        self._reset_open(gripper)

    def test_cancel_stops_the_motion(self, system: str) -> None:
        gripper = GRIPPERS[system]
        self._reset_open(gripper)
        send = self.client.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(command=JointState(position=[gripper.closed]))
        )
        rclpy.spin_until_future_complete(self.node, send, timeout_sec=5.0)
        handle = send.result()
        self.assertTrue(handle.accepted)
        spin_until(self.node, lambda: False, 0.1)
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        self.assertEqual(len(cancel.result().goals_canceling), 1)
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=5.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)
        # The controller holds the position it had when the goal was
        # cancelled: the gripper stops between start and goal.
        stopped = self._settled_position(gripper)
        span = abs(gripper.closed - gripper.opened)
        self.assertGreater(abs(stopped - gripper.opened), 0.05 * span)
        self.assertGreater(abs(stopped - gripper.closed), 0.05 * span)
        self._reset_open(gripper)

    def test_client_timeout_cancels_the_goal(self, system: str) -> None:
        gripper = GRIPPERS[system]
        self._reset_open(gripper)
        with self.assertRaises(TimeoutError):
            send_gripper_command(self.node, self.client, gripper.closed, 0.1)
        stopped = self._settled_position(gripper)
        span = abs(gripper.closed - gripper.opened)
        self.assertGreater(abs(stopped - gripper.closed), 0.05 * span)
        self._reset_open(gripper)

    def test_zz_goals_to_an_inactive_controller_never_finish(self, system: str) -> None:
        # Runs last (name order): it switches the controller off and on.
        gripper = GRIPPERS[system]
        switch = self.node.create_client(SwitchController, '/controller_manager/switch_controller')

        def set_active(active: bool) -> None:
            names = ['gripper_controller']
            request = SwitchController.Request(
                activate_controllers=names if active else [],
                deactivate_controllers=[] if active else names,
                strictness=SwitchController.Request.STRICT,
            )
            response = call_service(self.node, switch, request, 10.0)
            assert isinstance(response, SwitchController.Response)
            self.assertTrue(response.ok)

        self._reset_open(gripper)
        set_active(False)
        try:
            # The action server stays available and accepts the goal, but an
            # inactive controller never executes or finishes it.
            with self.assertRaises(TimeoutError):
                send_gripper_command(self.node, self.client, gripper.closed, 2.0)
            self.assertAlmostEqual(
                self._position(gripper), gripper.opened, delta=gripper.tolerance
            )
        finally:
            set_active(True)
        self.assertTrue(self._command(gripper.closed).accepted)
        self._reset_open(gripper)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

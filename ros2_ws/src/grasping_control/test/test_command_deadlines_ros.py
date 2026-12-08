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
Bounded asynchronous commands through the ROS 2 transport.

A stand-in gateway in this process (the ``/gripper/command`` action,
``/gripper/ready``, ``/gripper/command_outcomes`` and ``/joint_states``)
answers with chosen delays, so delayed acceptance, late results, missing
results and missing acceptance are reproduced exactly; the real gateway
and simulator are exercised by the integration tests. The application node
is spun by its own executor, and a heartbeat timer on it shows that no
callback blocked while a command was outstanding.
"""

import json
import threading
import time
import unittest

from control_msgs.action import ParallelGripperCommand
from grasping_control.adapters.franka import FINGER_JOINTS
from grasping_control.application.deadlines import CommandBudget
from grasping_control.application.grippers import create_session
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    MotionDisposition,
)
from grasping_control.application.resolution import ResolutionPolicy
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.session import GripperSession
from grasping_control.application.state import SessionState
from grasping_control.capabilities import load_capabilities
import launch
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse, ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

BUDGET = CommandBudget(
    acceptance_s=0.3, cancel_s=0.3, response_margin_s=0.5, gateway_execution_s=1.0
)
POLICY = ResolutionPolicy(default_timeout_s=0.5, gateway_execution_timeout_s=1.0)


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription([launch_testing.actions.ReadyToTest()])


class _Gateway(Node):
    """Answers goals as ``plan`` says: accept delay, result delay, outcome."""

    def __init__(self) -> None:
        super().__init__('stand_in_gateway')
        group = ReentrantCallbackGroup()
        self.plan: dict[str, object] = {}
        ActionServer(  # type: ignore[no-untyped-call]
            self,
            ParallelGripperCommand,
            '/gripper/command',
            execute_callback=self._execute,
            goal_callback=self._goal,
            cancel_callback=self._cancel,
            callback_group=group,
        )
        self.create_service(Trigger, '/gripper/ready', self._ready, callback_group=group)
        self._outcomes = self.create_publisher(String, '/gripper/command_outcomes', 10)
        self._joints = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.05, self._publish_joints, callback_group=group)

    def _ready(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        response.success, response.message = True, 'ready'
        return response

    def _publish_joints(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(FINGER_JOINTS)
        message.position = [0.03, 0.03]
        self._joints.publish(message)

    def _goal(self, _goal: ParallelGripperCommand.Goal) -> GoalResponse:
        time.sleep(float(self.plan.get('accept_after', 0.0)))  # type: ignore[arg-type]
        return GoalResponse.ACCEPT if self.plan.get('accept', True) else GoalResponse.REJECT

    def _cancel(self, _goal: ServerGoalHandle) -> CancelResponse:
        return CancelResponse.ACCEPT if self.plan.get('cancel', True) else CancelResponse.REJECT

    async def _execute(self, goal: ServerGoalHandle) -> ParallelGripperCommand.Result:
        delay = self.plan.get('result_after', 0.05)
        if delay is None:  # never answer (and refuse to cancel)
            await Future()  # type: ignore[no-untyped-call]  # nobody completes it
        end = time.monotonic() + float(delay)  # type: ignore[arg-type]
        while time.monotonic() < end and not goal.is_cancel_requested:
            time.sleep(0.01)
        outcome = 'canceled' if goal.is_cancel_requested else 'succeeded'
        if self.plan.get('outcome', True):
            report = {'goal_id': bytes(goal.goal_id.uuid).hex(), 'outcome': outcome}
            self._outcomes.publish(String(data=json.dumps(report)))
        if outcome == 'canceled':
            goal.canceled()  # type: ignore[no-untyped-call]  # holding the position
        else:
            goal.succeed()  # type: ignore[no-untyped-call]
        result = ParallelGripperCommand.Result()
        result.reached_goal = True
        result.state.position = [0.03]
        return result


class TestCommandDeadlines(unittest.TestCase):
    """Deadlines, late responses and missing responses over ROS 2."""

    gateway: _Gateway
    application: Node
    session: GripperSession
    beats: list[float]
    executors: list[MultiThreadedExecutor | SingleThreadedExecutor]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.gateway = _Gateway()
        cls.application = rclpy.create_node('deadline_application')
        transport = GatewayTransport(cls.application)
        observations = JointStateSource(cls.application)
        cls.session = create_session(
            load_capabilities(),
            'franka_hand',
            'parallel_gripper',
            transport,
            observations,
            POLICY,
            budget=BUDGET,
        )
        bind_session(cls.application, cls.session)
        cls.beats = []
        cls.application.create_timer(0.02, lambda: cls.beats.append(time.monotonic()))
        cls.executors = [MultiThreadedExecutor(num_threads=4), SingleThreadedExecutor()]
        cls.executors[0].add_node(cls.gateway)
        cls.executors[1].add_node(cls.application)
        for executor in cls.executors:
            threading.Thread(target=executor.spin, daemon=True).start()
        deadline = time.monotonic() + 10.0
        while (
            transport.readiness()
            or cls.session.get_observations().observation['aperture'].value is None
        ):
            assert time.monotonic() < deadline, transport.readiness()
            time.sleep(0.05)

    @classmethod
    def tearDownClass(cls) -> None:
        for executor in cls.executors:
            executor.shutdown(timeout_sec=1.0)
        rclpy.shutdown()

    def setUp(self) -> None:
        self.gateway.plan = {}
        if self.session.state.state is SessionState.RECOVERY_REQUIRED:
            self.session.recover('test reset')
        self.session.engaged = False

    def _run(self, timeout: float = 5.0) -> CommandResult:
        handle = self.session.move(0.06)
        deadline = time.monotonic() + timeout
        while not handle.done():
            self.assertLess(time.monotonic(), deadline, 'no result')
            time.sleep(0.02)
        result = handle.result()
        assert result is not None
        return result

    def _no_stall(self, since: float) -> None:
        gaps = [b - a for a, b in zip(self.beats, self.beats[1:], strict=False) if a >= since]
        self.assertTrue(gaps)
        self.assertLess(max(gaps), 0.25, 'an application callback blocked the executor')

    def test_on_time_success_carries_the_gateway_outcome(self) -> None:
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.SUCCEEDED)
        self.assertEqual(result.gateway_outcome, 'succeeded')
        self.assertFalse(result.late)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_a_missing_outcome_report_is_tolerated(self) -> None:
        self.gateway.plan = {'outcome': False}
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.SUCCEEDED)
        self.assertIsNone(result.gateway_outcome)

    def test_delayed_acceptance_is_never_on_time(self) -> None:
        self.gateway.plan = {'accept_after': 0.6, 'result_after': 1.0}
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.TIMEOUT)
        self.assertTrue(result.late and result.cancel_requested)
        self.assertTrue(any('accepted late' in e for e in result.errors))

    def test_the_execution_deadline_cancels_and_verifies(self) -> None:
        self.gateway.plan = {'result_after': 2.0}  # the command's own budget is 0.5 s
        start = time.monotonic()
        result = self._run()
        self.assertLess(time.monotonic() - start, 1.5)  # cancelled, not run to the end
        self.assertIs(result.status, ExecutionStatus.TIMEOUT)
        self.assertIn('cancelled at the application deadline', result.reason)
        self.assertTrue(result.late and result.cancel_acknowledged)
        self.assertIs(result.motion, MotionDisposition.STATIONARY)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_a_late_success_with_a_refused_cancel_is_a_timeout(self) -> None:
        self.gateway.plan = {'result_after': 0.8, 'cancel': False}
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.TIMEOUT)
        self.assertTrue(result.late)
        self.assertFalse(result.cancel_acknowledged)
        self.assertIn('the gateway refused the cancel request', result.errors)
        self.assertIs(self.session.state.state, SessionState.IDLE)  # stationary: resolved

    def test_a_rejection_is_reported(self) -> None:
        self.gateway.plan = {'accept': False}
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.REJECTED)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_a_missing_result_ends_unknown_without_blocking(self) -> None:
        self.gateway.plan = {'result_after': None, 'cancel': False}
        start = time.monotonic()
        result = self._run()
        elapsed = time.monotonic() - start
        self.assertIs(result.status, ExecutionStatus.UNKNOWN)
        self.assertIn('no terminal response', result.reason)
        self.assertGreater(elapsed, 1.4)  # acceptance + gateway timeout + margin
        self.assertIn('the gateway refused the cancel request', result.errors)
        self.assertIs(self.session.state.state, SessionState.RECOVERY_REQUIRED)
        self._no_stall(start)

    def test_z_a_missing_acceptance_ends_unknown(self) -> None:
        self.gateway.plan = {'accept_after': 2.5}  # beyond 0.3 + 1.0 + 0.5 s
        start = time.monotonic()
        result = self._run()
        self.assertIs(result.status, ExecutionStatus.UNKNOWN)
        self.assertIn('no acceptance or rejection', result.reason)
        self.assertGreater(time.monotonic() - start, 1.7)
        self.assertIs(self.session.state.state, SessionState.RECOVERY_REQUIRED)
        self._no_stall(start)
        time.sleep(1.0)  # the late acceptance and result arrive: ignored
        self.assertIs(self.session.state.state, SessionState.RECOVERY_REQUIRED)

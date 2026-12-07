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
Gripper command gateway: the supported path for commanding a simulated gripper.

The gateway offers ``/gripper/command`` (``control_msgs/action/ParallelGripperCommand``,
internal and replaceable). Each goal is validated against the gripper's
command interface and configured limits (grasping_control.validation and
grasping_control.limits) before anything is sent to the controller. A goal
that fails validation is rejected; nothing is forwarded, so the actuator does
not move. The reasons are logged and published as JSON on
``/gripper/command_rejections`` because the action has no error field.

A goal is also rejected while the gripper is not ready
(grasping_control.readiness): the controller's action server is unavailable,
controller_manager does not report the controller as active, or joint states
are stale. Readiness is polled; ``/gripper/ready`` (std_srvs/Trigger) reports
the current assessment.

Accepted goals are forwarded unchanged to the controller action (by default
``/gripper_controller/gripper_cmd``); feedback and result are relayed. Every
wait is bounded on a monotonic clock: the controller must accept the
forwarded goal within ``acceptance_timeout`` and then finish it within
``execution_timeout``. Otherwise the forwarded
goal is cancelled (waiting at most ``cancel_timeout`` for confirmation) and
the goal ends as ``timeout``. Cancelling a gateway goal cancels the forwarded
goal. Each accepted goal ends in one grasping_control.execution outcome,
published as JSON on ``/gripper/command_outcomes``. The timeouts are
parameters and can be changed at run time.

The controller action itself remains reachable. The gateway is the supported
path, not an access control mechanism; the bypass paths are listed in
docs/simulation/control-hardening.md.
"""

from __future__ import annotations

import json
from pathlib import Path
import threading
import time
from typing import Any

from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
from grasping_control.execution import check_timeout, classify, Outcome
from grasping_control.limits import GripperLimits, load_limits, validate
from grasping_control.readiness import assess, Observations, ReadinessIssue, ReadinessLimits
from grasping_control.validation import ValidationResult
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action.client import ActionClient
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse, ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

COMMAND_ACTION = '/gripper/command'
REJECTIONS_TOPIC = '/gripper/command_rejections'
OUTCOMES_TOPIC = '/gripper/command_outcomes'
READY_SERVICE = '/gripper/ready'
STATUS_PERIOD = 0.2  # s between controller status requests
DEADLINE_PERIOD = 0.01  # s between deadline checks
# Default timeouts (s), all on a monotonic wall clock.
TIMEOUTS = {'acceptance_timeout': 2.0, 'execution_timeout': 10.0, 'cancel_timeout': 2.0}
DEFAULT_CONTROLLER_ACTION = '/gripper_controller/gripper_cmd'


def validate_goal(limits: GripperLimits, goal: ParallelGripperCommand.Goal) -> ValidationResult:
    """Validate a ParallelGripperCommand goal against ``limits``."""
    command = goal.command
    return validate(
        limits,
        position=list(command.position),
        velocity=list(command.velocity),
        effort=list(command.effort),
        name=list(command.name),
    )


class GripperCommandGateway(Node):
    """Validate gripper goals and forward accepted ones to the controller."""

    def __init__(self) -> None:
        """Read parameters, load the gripper limits and create the interfaces."""
        super().__init__('gripper_command_gateway')
        # RcutilsLogger is not annotated.
        self._log: Any = self.get_logger()
        gripper = str(self.declare_parameter('gripper', '').value)
        limits_file = str(self.declare_parameter('limits_file', '').value)
        controller_action = str(
            self.declare_parameter('controller_action', DEFAULT_CONTROLLER_ACTION).value
        )
        self._controller_name = str(
            self.declare_parameter('controller_name', 'gripper_controller').value
        )
        controller_manager = str(
            self.declare_parameter('controller_manager', '/controller_manager').value
        )
        self._readiness_limits = ReadinessLimits(
            controller_status_timeout=float(
                self.declare_parameter('controller_status_timeout', 1.0).value
            ),
            joint_state_timeout=float(self.declare_parameter('joint_state_timeout', 0.5).value),
        )
        for name, default in TIMEOUTS.items():
            check_timeout(name, self.declare_parameter(name, default).value)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        all_limits = load_limits(Path(limits_file) if limits_file else None)
        if gripper not in all_limits:
            raise ValueError(f'unknown gripper {gripper!r}; choose one of {sorted(all_limits)}')
        self.limits = all_limits[gripper]
        group = ReentrantCallbackGroup()
        self._rejections = self.create_publisher(String, REJECTIONS_TOPIC, 10)
        self._controller = ActionClient(
            self, ParallelGripperCommand, controller_action, callback_group=group
        )
        # Readiness observations (monotonic times; None until first observed).
        self._joint_state_time: float | None = None
        self._status_time: float | None = None
        self._controller_state: str | None = None
        self._status_pending = False
        self._last_issues: list[str] | None = None
        self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            qos_profile_sensor_data,
            callback_group=group,
        )
        self._list_controllers = self.create_client(
            ListControllers, f'{controller_manager}/list_controllers', callback_group=group
        )
        self.create_timer(STATUS_PERIOD, self._poll_status, callback_group=group)
        self.create_service(Trigger, READY_SERVICE, self._on_ready, callback_group=group)
        # Bounded waits: (monotonic deadline, waiter), checked on a steady clock.
        self._waits: list[tuple[float, Future]] = []
        self._waits_lock = threading.Lock()
        self.create_timer(
            DEADLINE_PERIOD,
            self._expire_waits,
            callback_group=group,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._outcomes = self.create_publisher(String, OUTCOMES_TOPIC, 10)
        # Forwarded goal handles by gateway goal id, for cancellation.
        self._forwarded: dict[bytes, object] = {}
        self._server = ActionServer(
            self,
            ParallelGripperCommand,
            COMMAND_ACTION,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group,
        )
        self._log.info(
            f'{gripper}: {COMMAND_ACTION} -> {controller_action}; '
            f'joint {self.limits.joint}, position {self.limits.position}'
        )

    def _on_set_parameters(self, parameters: list[Parameter]) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name in TIMEOUTS:
                try:
                    check_timeout(parameter.name, parameter.value)
                except ValueError as error:
                    return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _timeout(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _bounded(self, future: Future, deadline: float) -> Future:
        """
        Return a future that completes when ``future`` does or at ``deadline``.

        Its result is True if ``future`` completed first, False on expiry.
        """
        waiter = Future()

        def complete(_: Future) -> None:
            with self._waits_lock:
                if not waiter.done():
                    waiter.set_result(True)

        with self._waits_lock:
            self._waits.append((deadline, waiter))
        future.add_done_callback(complete)
        return waiter

    def _expire_waits(self) -> None:
        now = time.monotonic()
        with self._waits_lock:
            for deadline, waiter in self._waits:
                if deadline <= now and not waiter.done():
                    waiter.set_result(False)
            self._waits = [(d, w) for d, w in self._waits if not w.done()]

    def _on_joint_state(self, _message: JointState) -> None:
        self._joint_state_time = time.monotonic()

    def _poll_status(self) -> None:
        if not self._status_pending and self._list_controllers.service_is_ready():
            self._status_pending = True
            future = self._list_controllers.call_async(ListControllers.Request())
            future.add_done_callback(self._on_status)
        self._log_readiness_change()

    def _on_status(self, future: Any) -> None:  # noqa: ANN401 (rclpy Future is untyped)
        self._status_pending = False
        response = future.result()
        if response is None:
            return
        states = {controller.name: controller.state for controller in response.controller}
        self._controller_state = states.get(self._controller_name)
        self._status_time = time.monotonic()

    def readiness_issues(self) -> list[ReadinessIssue]:
        """Return why the gripper is not ready now (empty if ready)."""
        server_ready = bool(self._controller.server_is_ready())
        now = time.monotonic()
        observations = Observations(
            action_server_ready=server_ready,
            controller_state=self._controller_state,
            controller_status_age=None if self._status_time is None else now - self._status_time,
            joint_state_age=None
            if self._joint_state_time is None
            else now - self._joint_state_time,
        )
        return assess(observations, self._controller_name, self._readiness_limits)

    def _log_readiness_change(self) -> None:
        # Log transitions only: when the set of issue codes changes.
        issues = self.readiness_issues()
        codes = [issue.code for issue in issues]
        if codes != self._last_issues:
            if issues:
                self._log.warning('gripper not ready: ' + '; '.join(map(str, issues)))
            else:
                self._log.info('gripper ready')
            self._last_issues = codes

    def _on_ready(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        issues = self.readiness_issues()
        response.success = not issues
        response.message = '; '.join(str(issue) for issue in issues) or 'ready'
        return response

    def _reject(self, reason: str, errors: list[dict[str, str]]) -> None:
        self._log.warning(
            f'rejected gripper goal: {reason}: ' + '; '.join(e['message'] for e in errors)
        )
        message = String()
        message.data = json.dumps({'reason': reason, 'errors': errors})
        self._rejections.publish(message)

    def _on_goal(self, goal: ParallelGripperCommand.Goal) -> GoalResponse:
        result = validate_goal(self.limits, goal)
        if not result.accepted:
            self._reject(
                'invalid command',
                [
                    {'code': e.code.value, 'field': e.field, 'message': str(e)}
                    for e in result.errors
                ],
            )
            return GoalResponse.REJECT
        issues = self.readiness_issues()
        if issues:
            self._reject(
                'not ready',
                [{'code': i.code, 'field': '', 'message': str(i)} for i in issues],
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        forwarded = self._forwarded.get(bytes(goal_handle.goal_id.uuid))
        if forwarded is not None:
            forwarded.cancel_goal_async()  # type: ignore[attr-defined]
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle: ServerGoalHandle) -> ParallelGripperCommand.Result:
        start = time.monotonic()
        outcome, detail, result = await self._forward(goal_handle)
        if outcome is Outcome.SUCCEEDED:
            goal_handle.succeed()
        elif outcome is Outcome.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        duration = time.monotonic() - start
        report = f'goal {outcome.value} after {duration:.3f} s' + (f': {detail}' if detail else '')
        if outcome in (Outcome.SUCCEEDED, Outcome.CANCELED):
            self._log.info(report)
        else:
            self._log.warning(report)
        message = String()
        message.data = json.dumps(
            {
                'goal_id': bytes(goal_handle.goal_id.uuid).hex(),
                'outcome': outcome.value,
                'detail': detail,
                'duration': round(duration, 4),
            }
        )
        self._outcomes.publish(message)
        return result

    async def _forward(
        self, goal_handle: ServerGoalHandle
    ) -> tuple[Outcome, str, ParallelGripperCommand.Result]:
        """Forward the goal to the controller; return (outcome, detail, result)."""
        empty = ParallelGripperCommand.Result()
        if not self._controller.server_is_ready():
            return Outcome.EXECUTION_FAILED, 'controller action server is not available', empty

        def relay(message: ParallelGripperCommand.Impl.FeedbackMessage) -> None:
            goal_handle.publish_feedback(message.feedback)

        # Forward exactly the validated goal.
        sent = self._controller.send_goal_async(goal_handle.request, feedback_callback=relay)
        acceptance = time.monotonic() + self._timeout('acceptance_timeout')
        if not await self._bounded(sent, acceptance):
            # Cancel the forwarded goal if the controller accepts it later.
            sent.add_done_callback(self._cancel_if_accepted)
            return Outcome.TIMEOUT, 'controller did not answer the goal request', empty
        forwarded = sent.result()
        if not forwarded.accepted:
            return Outcome.EXECUTION_FAILED, 'controller rejected the goal', empty
        # The execution deadline starts once the controller has accepted.
        deadline = time.monotonic() + self._timeout('execution_timeout')
        key = bytes(goal_handle.goal_id.uuid)
        self._forwarded[key] = forwarded
        try:
            if goal_handle.is_cancel_requested:
                forwarded.cancel_goal_async()
            finished = forwarded.get_result_async()
            if await self._bounded(finished, deadline):
                response = finished.result()
                outcome = classify(response.status, goal_handle.is_cancel_requested)
                detail = (
                    f'controller ended the goal with status {response.status}'
                    if outcome in (Outcome.PREEMPTED, Outcome.EXECUTION_FAILED)
                    else ''
                )
                return outcome, detail, response.result
            # Deadline expired: cancel and wait (bounded) for confirmation.
            forwarded.cancel_goal_async()
            confirm = time.monotonic() + self._timeout('cancel_timeout')
            if await self._bounded(finished, confirm):
                response = finished.result()
                if classify(response.status, True) is Outcome.CANCELED:
                    detail = 'execution deadline expired; forwarded goal cancelled'
                else:
                    detail = (
                        'execution deadline expired; the controller ended the goal with '
                        f'status {response.status} before the cancellation took effect'
                    )
                return Outcome.TIMEOUT, detail, response.result
            detail = 'execution deadline expired; cancellation not confirmed by the controller'
            return Outcome.TIMEOUT, detail, empty
        finally:
            del self._forwarded[key]

    @staticmethod
    def _cancel_if_accepted(sent: Future) -> None:
        handle = sent.result()
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()


def main(args: list[str] | None = None) -> None:
    """Run the gateway until shutdown."""
    rclpy.init(args=args)
    try:
        node = GripperCommandGateway()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try_shutdown()

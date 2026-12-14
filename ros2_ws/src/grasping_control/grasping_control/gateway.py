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

Accepted goals are executed through one of two backends (parameter
``backend``):

- ``parallel_gripper``: the goal is forwarded unchanged to
  parallel_gripper_controller (``/gripper_controller/gripper_cmd``); feedback
  and result are relayed. The servo models have no speed or effort input, so
  speed and effort are rejected as unsupported.
- ``trajectory`` (actuation force_pid): the position reference is ramped at
  the commanded speed (or the configured default) by joint_trajectory_controller
  (``/gripper_controller/follow_joint_trajectory``); after the ramp the gateway
  decides from the measured position whether the goal was reached or stalled
  (grasping_control.trajectory). See docs/simulation/speed-control-design.md.
  Before the ramp, the goal's effort limit (or the configured default) is
  set as the output clamp of mujoco_ros2_control's position PID (parameters
  of ``effort_parameters_node``); if that fails, the goal ends as
  ``execution_failed`` without moving. See
  docs/simulation/effort-control-design.md.

``/gripper/adjust_effort`` (grasping_interfaces/AdjustEffort, trajectory
backend only) changes the effort limit of the executing goal, or of the
last goal that succeeded while no other goal has started (its target is
still commanded), **without** a new trajectory: the gateway sets the same
PID output clamp and nothing else (grasping_control.adjustment). It
applies only to the goal the request names, within the gripper's effort
range, by at most ``effort_max_step`` per adjustment (0: a quarter of the
range) and at most once per ``effort_min_interval`` s, from the limit the
client states it expects, never while that goal is being cancelled, after it ended
unconfirmed, while the gripper is not ready, or while another adjustment
or a goal is setting the limit. The answer says the limit was set, not
that any force was reached.

Every wait is bounded on a monotonic clock: the controller must accept the
forwarded goal within ``acceptance_timeout`` and finish it within
``execution_timeout``, both counted from the forwarded request. Otherwise
the forwarded goal is cancelled (waiting at most ``cancel_timeout`` for
confirmation) and the goal ends as ``timeout``. Cancelling a gateway goal cancels the forwarded
goal; if the controller does not confirm within ``cancel_timeout``, the goal
ends as ``execution_failed`` (the controller's state is then unknown).
Each accepted goal ends in one grasping_control.execution outcome, published
as JSON on ``/gripper/command_outcomes``. The timeouts are
parameters and can be changed at run time.

The controller action itself remains reachable. The gateway is the supported
path, not an access control mechanism; the bypass paths are listed in
docs/simulation/control-hardening.md.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import json
from pathlib import Path
import threading
import time
from typing import Any

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
from grasping_control.adjustment import (
    ADJUST_SERVICE,
    AdjustmentBounds,
    Code,
    DEFAULT_MIN_INTERVAL_S,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
    EffortArbiter,
)
from grasping_control.boundary import STARTUP_PARAMETERS
from grasping_control.execution import check_timeout, classify, Outcome, STATUS_SUCCEEDED
from grasping_control.limits import GripperLimits, load_limits, validate
from grasping_control.readiness import assess, Observations, ReadinessIssue, ReadinessLimits
from grasping_control.trajectory import ramp_duration, Settled, settled
from grasping_control.validation import ValidationResult
from grasping_interfaces.srv import AdjustEffort
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.msg import (
    ParameterDescriptor,
    ParameterType,
    ParameterValue,
    SetParametersResult,
)
from rcl_interfaces.srv import SetParameters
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
from rclpy.utilities import ok, try_shutdown
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

COMMAND_ACTION = '/gripper/command'
REJECTIONS_TOPIC = '/gripper/command_rejections'
OUTCOMES_TOPIC = '/gripper/command_outcomes'
READY_SERVICE = '/gripper/ready'
STATUS_PERIOD = 0.2  # s between controller status requests
# A status request unanswered this long is dropped and sent again: the
# controller manager can fail to deliver a response under load ("failed to
# send response ... (timeout)"), and a lost response must not stop polling.
STATUS_REQUEST_TIMEOUT = 1.0  # s
DEADLINE_PERIOD = 0.01  # s between deadline checks
# Default timeouts (s), all on a monotonic wall clock.
# Detail of a goal whose client cancellation the controller did not confirm
# within cancel_timeout (see GripperCommandGateway._bound_by_cancel).
CANCEL_NOT_CONFIRMED = 'cancellation not confirmed by the controller within cancel_timeout'
TIMEOUTS = {'acceptance_timeout': 2.0, 'execution_timeout': 10.0, 'cancel_timeout': 2.0}
BACKENDS = {
    'parallel_gripper': '/gripper_controller/gripper_cmd',
    'trajectory': '/gripper_controller/follow_joint_trajectory',
}
SETTLE_PERIOD = 0.02  # s between completion checks after a ramp
# A step of a goal or an adjustment that takes longer than this (wall time) is
# logged with its duration, so that a slow host shows where the time went.
SLOW_STEP = 0.1  # s
# Node whose position PID (pid_gains.position.<joint>) closes the force_pid
# loop; its output clamp is the effort limit.
EFFORT_PARAMETERS_NODE = '/mujoco_ros2_control_node'
HISTORY = 1000  # joint state samples kept (10 s at 100 Hz)


def effort_parameters(joint: str, effort: float) -> list[ParameterMessage]:
    """Return the PID output clamp parameters that limit ``joint`` to ``effort``."""
    return [
        ParameterMessage(
            name=f'pid_gains.position.{joint}.{name}',
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value),
        )
        for name, value in (('u_clamp_max', effort), ('u_clamp_min', -effort))
    ]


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


@dataclass
class _Wait:
    """A bounded wait: ``waiter`` ends False at ``deadline`` unless it ended before."""

    deadline: float  # time.monotonic()
    waiter: Future
    expired: bool = False  # a deadline check has found the deadline passed


class GripperCommandGateway(Node):
    """Validate gripper goals and forward accepted ones to the controller."""

    def __init__(self) -> None:
        """Read parameters, load the gripper limits and create the interfaces."""
        super().__init__('gripper_command_gateway')
        # RcutilsLogger is not annotated.
        self._log: Any = self.get_logger()
        gripper = str(self._startup('gripper', ''))
        limits_file = str(self._startup('limits_file', ''))
        self._backend = str(self._startup('backend', 'parallel_gripper'))
        if self._backend not in BACKENDS:
            raise ValueError(f'unknown backend {self._backend!r}; choose one of {list(BACKENDS)}')
        controller_action = str(self._startup('controller_action', BACKENDS[self._backend]))
        self._controller_name = str(self._startup('controller_name', 'gripper_controller'))
        controller_manager = str(self._startup('controller_manager', '/controller_manager'))
        self._readiness_limits = ReadinessLimits(
            controller_status_timeout=float(self._startup('controller_status_timeout', 2.0)),
            joint_state_timeout=float(self._startup('joint_state_timeout', 1.0)),
        )
        effort_node = str(self._startup('effort_parameters_node', EFFORT_PARAMETERS_NODE))
        for name, default in TIMEOUTS.items():
            check_timeout(name, self.declare_parameter(name, default).value)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        all_limits = load_limits(Path(limits_file) if limits_file else None)
        if gripper not in all_limits:
            raise ValueError(f'unknown gripper {gripper!r}; choose one of {sorted(all_limits)}')
        self.limits = all_limits[gripper]
        if self._backend == 'parallel_gripper':
            # The servo models have no speed or effort input.
            self.limits = replace(self.limits, speed=None, effort=None)
        elif self.limits.completion is None:
            raise ValueError(f'{gripper}: the trajectory backend needs completion settings')
        group = ReentrantCallbackGroup()
        self._rejections = self.create_publisher(String, REJECTIONS_TOPIC, 10)
        action_type = (
            ParallelGripperCommand
            if self._backend == 'parallel_gripper'
            else FollowJointTrajectory
        )
        self._controller = ActionClient(self, action_type, controller_action, callback_group=group)
        # Measured position of the actuated joint: (simulation time, position).
        self._history: deque[tuple[float, float]] = deque(maxlen=HISTORY)
        # The goal executing now, and goals replaced by a newer one.
        self._active: bytes | None = None
        self._preempted: set[bytes] = set()
        # Readiness observations (monotonic times; None until first observed).
        self._joint_state_time: float | None = None
        self._status_time: float | None = None
        self._controller_state: str | None = None
        self._status_pending: Any = None  # the unanswered request's future, if any
        self._status_sent = 0.0  # monotonic time it was sent
        self._status_lost = 0  # requests dropped unanswered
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
        self._set_effort = self.create_client(
            SetParameters, f'{effort_node}/set_parameters', callback_group=group
        )
        self.create_timer(STATUS_PERIOD, self._poll_status, callback_group=group)
        self.create_service(Trigger, READY_SERVICE, self._on_ready, callback_group=group)
        # Bounded waits, checked on a steady clock.
        self._waits: list[_Wait] = []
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
        # Goals whose cancellation the gateway accepted. rclpy marks a goal as
        # cancelling only after _on_cancel returns, so a forwarded goal
        # registered in between would otherwise miss the cancellation:
        # registration and _on_cancel exchange it under _cancel_lock.
        self._cancel_lock = threading.Lock()
        self._cancels: set[bytes] = set()
        # The wait for each forwarded goal's result, so that a client
        # cancellation can bound it by cancel_timeout (_on_cancel).
        self._result_waits: dict[bytes, Future] = {}
        effort_range = self.limits.effort
        bounds = (
            None
            if effort_range is None
            else AdjustmentBounds.default(
                effort_range.low,
                effort_range.high,
                effort_range.unit,
                float(self.declare_parameter('effort_max_step', 0.0).value),
                float(self.declare_parameter('effort_min_interval', DEFAULT_MIN_INTERVAL_S).value),
            )
        )
        # The trajectory backend keeps commanding a succeeded goal's target
        # (joint_trajectory_controller holds its last point), so that goal
        # stays adjustable until another goal starts.
        self._arbiter = EffortArbiter(self.limits.joint, bounds, retain=bounds is not None)
        # The parameter call of the adjustment being applied: a new goal
        # waits for it before setting its own limit.
        self._adjusting: Future | None = None
        # Applied adjustment ids per goal (reported with the goal's outcome).
        self._adjustments: dict[str, list[str]] = {}
        self.create_service(AdjustEffort, ADJUST_SERVICE, self._on_adjust, callback_group=group)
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
            f'{gripper}: {COMMAND_ACTION} -> {controller_action} ({self._backend}); '
            f'joint {self.limits.joint}, position {self.limits.position}, '
            f'speed {self.limits.speed or "unsupported"}, '
            f'effort {self.limits.effort or "unsupported"}'
        )

    def _startup(self, name: str, default: str | float) -> str | float:
        """Declare a read-only start-up parameter (boundary.STARTUP_PARAMETERS)."""
        assert name in STARTUP_PARAMETERS, name
        descriptor = ParameterDescriptor(read_only=True, description='set at start-up only')
        value: str | float = self.declare_parameter(name, default, descriptor).value
        return value

    def _on_set_parameters(self, parameters: list[Parameter]) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name in TIMEOUTS:
                try:
                    check_timeout(parameter.name, parameter.value)
                except ValueError as error:
                    return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _log_slow(self, step: str, since: float) -> None:
        """Log ``step``'s wall duration since ``since`` if it exceeds SLOW_STEP."""
        elapsed = time.monotonic() - since
        if elapsed > SLOW_STEP:
            self._log.info(f'slow step: {step} took {elapsed:.3f} s')

    def _timeout(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _bounded(self, future: Future, deadline: float, *, confirmation: bool = False) -> Future:
        """
        Return a future that completes when ``future`` does or at ``deadline``.

        Its result is True if ``future`` completed by ``deadline``, False
        otherwise. A completion observed only after the deadline counts as
        expiry: on a loaded host the deadline timer can run late, and a
        result that arrives late must not count as in time.

        With ``confirmation`` the wait is for a confirmation (that the
        controller ended a goal), not for an action in time: a confirmation
        observed after the deadline, because the gateway itself was stalled,
        is still a confirmation.
        """
        waiter = Future()

        def complete(_: Future) -> None:
            in_time = confirmation or time.monotonic() <= deadline
            with self._waits_lock:
                if not waiter.done():
                    waiter.set_result(in_time)

        with self._waits_lock:
            self._waits.append(_Wait(deadline, waiter))
        future.add_done_callback(complete)
        return waiter

    def _expire_waits(self) -> None:
        """
        End the waits whose deadline has passed.

        A wait is ended on the tick after the one that first found it
        expired. After a stall of the whole process the deadline timer can be
        served before a result that arrived during the stall; the next tick
        comes only after the executor has served the other ready callbacks,
        so a result that had already arrived is taken into account.
        """
        now = time.monotonic()
        with self._waits_lock:
            for wait in self._waits:
                if wait.waiter.done() or wait.deadline > now:
                    continue
                if wait.expired:
                    wait.waiter.set_result(False)
                else:
                    wait.expired = True
            self._waits = [wait for wait in self._waits if not wait.waiter.done()]

    def _on_joint_state(self, message: JointState) -> None:
        self._joint_state_time = time.monotonic()
        if self.limits.joint in message.name:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            position = float(message.position[message.name.index(self.limits.joint)])
            self._history.append((stamp, position))

    async def _sleep(self, seconds: float) -> None:
        await self._bounded(Future(), time.monotonic() + seconds)

    def _poll_status(self) -> None:
        now = time.monotonic()
        pending = self._status_pending
        if pending is not None and now - self._status_sent > STATUS_REQUEST_TIMEOUT:
            # Lost (never answered): stop waiting for it and ask again.
            self._list_controllers.remove_pending_request(pending)
            self._status_pending = None
            self._status_lost += 1
            self.get_logger().warning(
                f'controller status request unanswered for {now - self._status_sent:.1f} s; '
                f'sending another ({self._status_lost} lost so far)'
            )
        if self._status_pending is None and self._list_controllers.service_is_ready():
            future = self._list_controllers.call_async(ListControllers.Request())
            self._status_pending = future
            self._status_sent = now
            future.add_done_callback(self._on_status)
        self._log_readiness_change()

    def _on_status(self, future: Any) -> None:  # noqa: ANN401 (rclpy Future is untyped)
        if future is self._status_pending:
            self._status_pending = None
        if future.cancelled():
            return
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
        key = bytes(goal_handle.goal_id.uuid)
        self._arbiter.cancel_requested(key.hex())
        with self._cancel_lock:
            self._cancels.add(key)
            forwarded = self._forwarded.get(key)
        if forwarded is not None:
            forwarded.cancel_goal_async()  # type: ignore[attr-defined]
            self._bound_by_cancel(key)
        return CancelResponse.ACCEPT

    def _bound_by_cancel(self, key: bytes) -> None:
        """
        Stop waiting for the forwarded result ``cancel_timeout`` after a cancellation.

        A controller can accept a cancellation and never end its goal:
        parallel_gripper_controller 4.43.1 leaves a goal without a result
        when its own success or stall check sets the result just before
        the cancellation arrives (realtime_tools then refuses to succeed a
        goal that is being cancelled). Without this bound the gateway goal
        would wait for the whole execution deadline.
        """
        waiter = self._result_waits.get(key)
        if waiter is not None:
            with self._waits_lock:
                deadline = time.monotonic() + self._timeout('cancel_timeout')
                self._waits.append(_Wait(deadline, waiter))

    async def _await_result(
        self, goal_handle: ServerGoalHandle, finished: Future, deadline: float
    ) -> bool:
        """Wait for the forwarded result until ``deadline``, or a cancellation's bound."""
        key = bytes(goal_handle.goal_id.uuid)
        waiter = self._bounded(finished, deadline)
        self._result_waits[key] = waiter
        try:
            if self._cancel_requested(goal_handle):
                self._bound_by_cancel(key)
            return bool(await waiter)
        finally:
            del self._result_waits[key]

    def _cancel_requested(self, goal_handle: ServerGoalHandle) -> bool:
        """Return whether the gateway accepted a cancellation of ``goal_handle``."""
        with self._cancel_lock:
            accepted = bytes(goal_handle.goal_id.uuid) in self._cancels
        return accepted or bool(goal_handle.is_cancel_requested)

    def _register_forwarded(self, goal_handle: ServerGoalHandle, forwarded: object) -> bool:
        """
        Register ``goal_handle``'s forwarded goal; return whether it must be cancelled now.

        Under _cancel_lock: either _on_cancel finds the forwarded goal and
        cancels it, or the cancellation is already recorded here.
        """
        key = bytes(goal_handle.goal_id.uuid)
        with self._cancel_lock:
            self._forwarded[key] = forwarded
            return key in self._cancels or bool(goal_handle.is_cancel_requested)

    def _unconfirmed_cancel(self, goal_handle: ServerGoalHandle, deadline: float) -> bool:
        """Return whether a wait ended early because a cancellation was not confirmed."""
        return self._cancel_requested(goal_handle) and time.monotonic() < deadline

    async def _execute(self, goal_handle: ServerGoalHandle) -> ParallelGripperCommand.Result:
        start = time.monotonic()
        key = bytes(goal_handle.goal_id.uuid)
        if self._active is not None:
            self._preempted.add(self._active)
        self._active = key
        self._arbiter.goal_started(key.hex())
        self._adjustments[key.hex()] = []
        outcome = Outcome.EXECUTION_FAILED  # if execution raises
        try:
            if self._backend == 'parallel_gripper':
                outcome, detail, result = await self._forward(goal_handle)
            else:
                outcome, detail, result = await self._ramp(goal_handle)
        finally:
            # The limit last set for this goal (None: unknown), before it ends.
            final_effort = self._arbiter.effort if self._arbiter.active == key.hex() else None
            self._arbiter.goal_ended(key.hex(), outcome.value)
            if self._active == key:
                self._active = None
            self._preempted.discard(key)
            with self._cancel_lock:
                self._cancels.discard(key)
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
        speed, effort = self._inputs(goal_handle.request)
        message = String()
        message.data = json.dumps(
            {
                'goal_id': bytes(goal_handle.goal_id.uuid).hex(),
                'outcome': outcome.value,
                'detail': detail,
                'duration': round(duration, 4),
                # The speed and effort limits applied (None: not supported).
                'speed': speed,
                'effort': effort,
                # Effort adjustments applied during the goal (ids), and the
                # limit last set (None: unknown or unsupported).
                'adjustments': self._adjustments.pop(key.hex(), []),
                'final_effort': final_effort,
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
        requested = time.monotonic()
        sent = self._controller.send_goal_async(goal_handle.request, feedback_callback=relay)
        acceptance = requested + self._timeout('acceptance_timeout')
        if not await self._bounded(sent, acceptance):
            # Cancel the forwarded goal if the controller accepts it later.
            sent.add_done_callback(self._cancel_if_accepted)
            return Outcome.TIMEOUT, 'controller did not answer the goal request', empty
        forwarded = sent.result()
        if not forwarded.accepted:
            return Outcome.EXECUTION_FAILED, 'controller rejected the goal', empty
        # The execution deadline is counted from the request: the gateway may
        # observe the acceptance late (when it is stalled), and that must not
        # extend the deadline.
        deadline = requested + self._timeout('execution_timeout')
        key = bytes(goal_handle.goal_id.uuid)
        cancel = self._register_forwarded(goal_handle, forwarded)
        try:
            if cancel:
                forwarded.cancel_goal_async()
            finished = forwarded.get_result_async()
            if await self._await_result(goal_handle, finished, deadline):
                response = finished.result()
                outcome = classify(response.status, self._cancel_requested(goal_handle))
                detail = (
                    f'controller ended the goal with status {response.status}'
                    if outcome in (Outcome.PREEMPTED, Outcome.EXECUTION_FAILED)
                    else ''
                )
                return outcome, detail, response.result
            if self._unconfirmed_cancel(goal_handle, deadline):
                return Outcome.EXECUTION_FAILED, CANCEL_NOT_CONFIRMED, empty
            # Deadline expired: cancel and wait (bounded) for confirmation.
            forwarded.cancel_goal_async()
            confirm = time.monotonic() + self._timeout('cancel_timeout')
            if await self._bounded(finished, confirm, confirmation=True):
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

    async def _ramp(
        self, goal_handle: ServerGoalHandle
    ) -> tuple[Outcome, str, ParallelGripperCommand.Result]:
        """Execute the goal as a speed-limited ramp; return (outcome, detail, result)."""
        start = time.monotonic()
        empty = ParallelGripperCommand.Result()
        key = bytes(goal_handle.goal_id.uuid)
        command = validate_goal(self.limits, goal_handle.request).command
        assert command is not None  # validated when the goal was accepted
        speed, effort = self._inputs(goal_handle.request)
        assert speed is not None and self.limits.completion is not None
        if not self._controller.server_is_ready():
            return Outcome.EXECUTION_FAILED, 'controller action server is not available', empty
        if not self._history:
            return Outcome.EXECUTION_FAILED, 'no measured position of the joint', empty
        if effort is not None:
            adjusting = self._adjusting
            if adjusting is not None and not adjusting.done():
                # Let the adjustment in flight finish first: the goal's own
                # limit must be the last one set.
                limit = time.monotonic() + self._timeout('acceptance_timeout')
                await self._bounded(adjusting, limit, confirmation=True)
            failure, _ = await self._apply_effort(effort)
            if failure:
                return Outcome.EXECUTION_FAILED, f'effort limit not applied: {failure}', empty
            self._arbiter.goal_effort(key.hex(), effort)
            if key in self._preempted:
                return Outcome.PREEMPTED, 'replaced by a newer goal', empty
        start_position = self._history[-1][1]
        duration = ramp_duration(start_position, command.position, speed)
        requested = time.monotonic()
        self._log_slow('trajectory dispatch after the goal started', start)
        sent = self._controller.send_goal_async(self._trajectory(command.position, duration))
        accepted = await self._bounded(sent, requested + self._timeout('acceptance_timeout'))
        self._log_slow('trajectory acceptance', requested)
        if not accepted:
            sent.add_done_callback(self._cancel_if_accepted)
            return Outcome.TIMEOUT, 'controller did not answer the goal request', empty
        forwarded = sent.result()
        if not forwarded.accepted:
            return Outcome.EXECUTION_FAILED, 'controller rejected the trajectory', empty
        deadline = requested + self._timeout('execution_timeout')  # as in _forward
        cancel = self._register_forwarded(goal_handle, forwarded)
        try:
            if cancel:
                forwarded.cancel_goal_async()
            finished = forwarded.get_result_async()
            if not await self._await_result(goal_handle, finished, deadline):
                if self._unconfirmed_cancel(goal_handle, deadline):
                    return Outcome.EXECUTION_FAILED, CANCEL_NOT_CONFIRMED, empty
                # JTC holds the current position when its goal is cancelled.
                forwarded.cancel_goal_async()
                confirm = time.monotonic() + self._timeout('cancel_timeout')
                if not await self._bounded(finished, confirm, confirmation=True):
                    detail = (
                        'execution deadline expired during the ramp; cancellation not confirmed'
                    )
                elif finished.result().status == STATUS_SUCCEEDED:
                    detail = (
                        'execution deadline expired; the trajectory had ended before the '
                        'cancellation took effect'
                    )
                else:
                    detail = 'execution deadline expired during the ramp; trajectory cancelled'
                return Outcome.TIMEOUT, detail, self._result(command.position, None)
            response = finished.result()
        finally:
            del self._forwarded[key]
        if key in self._preempted:
            return Outcome.PREEMPTED, 'replaced by a newer goal', empty
        if self._cancel_requested(goal_handle):
            return Outcome.CANCELED, '', self._result(command.position, None)
        if response.status != STATUS_SUCCEEDED:
            detail = (
                f'trajectory ended with status {response.status} '
                f'(error {response.result.error_code}: {response.result.error_string})'
            )
            return Outcome.EXECUTION_FAILED, detail, empty
        return await self._settle(goal_handle, command.position, deadline)

    def _inputs(self, goal: ParallelGripperCommand.Goal) -> tuple[float | None, float | None]:
        """Return the (speed, effort) limits applied to ``goal``: given or default."""
        command = validate_goal(self.limits, goal).command
        assert command is not None  # validated when the goal was accepted
        speed = command.speed
        if speed is None and self.limits.speed is not None:
            speed = self.limits.speed.default
        effort = command.effort
        if effort is None and self.limits.effort is not None:
            effort = self.limits.effort.default
        return speed, effort

    async def _apply_effort(
        self, effort: float, within: float | None = None
    ) -> tuple[str, float | None]:
        """
        Set the PID output clamp to ``effort``; return ('' or why it failed, call time).

        The call time is the wall time of the parameter call alone (None if
        it was not made): the simulator's share, which the gateway does not
        control. Wait at most ``within`` seconds (default: the acceptance
        timeout). An unanswered call may still be applied later: the limit is
        then unknown.
        """
        if not self._set_effort.service_is_ready():
            return f'{self._set_effort.srv_name} is not available', None
        request = SetParameters.Request(parameters=effort_parameters(self.limits.joint, effort))
        sent = time.monotonic()
        call = self._set_effort.call_async(request)
        wait = self._timeout('acceptance_timeout') if within is None else within
        answered = await self._bounded(call, sent + wait)
        elapsed = time.monotonic() - sent
        self._log_slow(f'{self._set_effort.srv_name} round trip', sent)
        if not answered:
            return f'{self._set_effort.srv_name} did not answer within {wait:.3f} s', elapsed
        refused = [result.reason for result in call.result().results if not result.successful]
        return '; '.join(refused) or ('' if call.result().results else 'no result'), elapsed

    async def _on_adjust(
        self, message: AdjustEffort.Request, response: AdjustEffort.Response
    ) -> AdjustEffort.Response:
        """Set the executing goal's effort limit without a new trajectory, if allowed."""
        received = time.monotonic()
        request = EffortAdjustmentRequest.from_message(message)
        decision = self._arbiter.check(request, received)
        bounds = self._arbiter.bounds
        applied = decision.previous_effort
        actuation: float | None = None
        issues = self.readiness_issues() if decision.allowed else []
        if issues:
            decision = replace(
                decision,
                code=Code.NOT_APPLIED,
                message='gripper not ready: ' + '; '.join(str(issue) for issue in issues),
            )
        if decision.allowed:
            self._arbiter.begin(request.adjustment_id)
            done = Future()
            self._adjusting = done
            # Within the client's deadline (it stops waiting then) and the
            # gateway's own acceptance timeout, whichever is shorter.
            limit = min(request.deadline_s, self._timeout('acceptance_timeout'))
            try:
                failure, actuation = await self._apply_effort(request.requested_effort, limit)
            finally:
                done.set_result(True)
            if failure:
                self._arbiter.failed(decision)
                decision = replace(
                    decision, code=Code.NOT_APPLIED, message=f'effort limit not set: {failure}'
                )
                applied = None
            else:
                self._arbiter.applied(decision, request.requested_effort, time.monotonic())
                applied = request.requested_effort
                # Reported with the goal's outcome while it executes; a retained
                # goal's adjustments are reported by their answers only.
                if decision.goal_id in self._adjustments:
                    self._adjustments[decision.goal_id].append(request.adjustment_id)
                decision = replace(
                    decision, message='effort limit set; the actual force is not measured'
                )
        result = EffortAdjustmentResult(
            request.adjustment_id,
            decision.code,
            decision.message,
            decision.goal_id,
            decision.phase,
            decision.previous_effort,
            applied,
            bounds,
            self._history[-1][0] if self._history else None,
            time.monotonic() - received,
            actuation,
        )
        report = (
            f'effort adjustment {request.adjustment_id} for goal {request.owner_goal_id}: '
            f'{result.code.value} ({result.message}); {result.previous_effort} -> '
            f'{result.applied_effort} {"" if bounds is None else bounds.unit}'
        )
        if result.applied:
            self._log.info(report)
        else:
            self._log.warning(report)
        result.to_message(response)
        return response

    async def _settle(
        self, goal_handle: ServerGoalHandle, target: float, deadline: float
    ) -> tuple[Outcome, str, ParallelGripperCommand.Result]:
        """After the ramp, wait until the joint reached the target or stalled."""
        key = bytes(goal_handle.goal_id.uuid)
        assert self.limits.completion is not None
        ramp_end = self._history[-1][0] if self._history else 0.0
        while True:
            if key in self._preempted:
                return (
                    Outcome.PREEMPTED,
                    'replaced by a newer goal',
                    ParallelGripperCommand.Result(),
                )
            if self._cancel_requested(goal_handle):
                await self._hold()
                return Outcome.CANCELED, '', self._result(target, None)
            # The deadline first: a goal never succeeds after it.
            if time.monotonic() >= deadline:
                await self._hold()
                detail = 'execution deadline expired before the joint settled; position held'
                return Outcome.TIMEOUT, detail, self._result(target, None)
            samples = [sample for sample in self._history if sample[0] >= ramp_end]
            state = settled(samples, target, self.limits.completion)
            if state is not None:
                return Outcome.SUCCEEDED, '', self._result(target, state)
            feedback = ParallelGripperCommand.Feedback()
            feedback.state = self._result(target, None).state
            goal_handle.publish_feedback(feedback)
            await self._sleep(SETTLE_PERIOD)

    def _trajectory(self, target: float, duration: float) -> FollowJointTrajectory.Goal:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [self.limits.joint]
        seconds = int(duration)
        point = JointTrajectoryPoint(
            positions=[target],
            time_from_start=Duration(sec=seconds, nanosec=int((duration - seconds) * 1e9)),
        )
        goal.trajectory.points = [point]
        return goal

    async def _hold(self) -> None:
        """Command the measured position, stopping the joint where it is."""
        if self._history:
            position = self._history[-1][1]
            sent = self._controller.send_goal_async(self._trajectory(position, 0.01))
            await self._bounded(sent, time.monotonic() + self._timeout('acceptance_timeout'))

    def _result(self, target: float, state: Settled | None) -> ParallelGripperCommand.Result:
        """Return a result with the measured position (no effort: not measured)."""
        result = ParallelGripperCommand.Result()
        result.state.name = [self.limits.joint]
        if self._history:
            result.state.position = [self._history[-1][1]]
        result.reached_goal = state is Settled.REACHED
        result.stalled = state is Settled.STALLED
        return result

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
        # The signal handler may have shut the context down already.
        if ok():
            try_shutdown()

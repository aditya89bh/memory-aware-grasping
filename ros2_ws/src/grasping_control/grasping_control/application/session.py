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
The gripper execution session: one gripper, one backend, one active command.

A ``GripperSession`` binds a gripper adapter (translation), its capability
profile, a command transport (the gateway's action), an observation source
(``/joint_states``) and the command execution state. It implements
``GripperProtocol``; policies use it without gripper-specific code.

The session never blocks: dispatching returns a handle, and the transport
reports acceptance, results and cancellation responses through callbacks.
The transport and observation source are protocols so the session runs
without ROS 2 in tests; grasping_control.application.ros provides the ROS 2
implementations.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
import itertools
import threading
import time
from typing import Protocol

from grasping_control.adapters.common import GripperAdapter, JointSample, NativeCommand
from grasping_control.application.capabilities import ApplicationCapabilities
from grasping_control.application.deadlines import CommandBudget, CommandDeadlines
from grasping_control.application.execution_status import (
    classify_execution,
    ExecutionEvidence,
)
from grasping_control.application.motion import MotionMonitor, MotionSettings
from grasping_control.application.protocol import (
    BusyError,
    CommandHandle,
    GripEngagedError,
    NotReadyError,
    OperationRefusedError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    MotionDisposition,
    NativeParameter,
    ObservationSnapshot,
    Operation,
    ResolvedCommand,
    Stamp,
)
from grasping_control.application.state import (
    SessionEvent,
    SessionState,
    SessionStateMachine,
    StateError,
)


class ObservationSource(Protocol):
    """The latest joint state and the clock it is stamped with."""

    def latest(self) -> JointSample | None:
        """Return the latest joint state, or None if none was received."""
        ...

    def now(self) -> float:
        """Return the current time on the joint states' clock (ROS time)."""
        ...


@dataclass(frozen=True)
class GatewayResponse:
    """The terminal response of a gateway goal (ParallelGripperCommand)."""

    action_status: int  # action_msgs/GoalStatus code
    reached_goal: bool
    stalled: bool
    position: float | None = None  # measured native position, if reported
    gateway_outcome: str | None = None  # from /gripper/command_outcomes, if received
    detail: str = ''
    # When the response reached the transport, on the session's monotonic
    # clock (None: when it is delivered). Lateness is judged at arrival, so
    # a transport waiting briefly for the outcome report adds no delay.
    received: float | None = None


@dataclass(frozen=True)
class GoalCallbacks:
    """How a transport reports on one goal; each is called at most once."""

    accepted: Callable[[], None]
    rejected: Callable[[str], None]  # reason
    finished: Callable[[GatewayResponse], None]
    failed: Callable[[str], None]  # no reliable response (communication loss)
    cancel_response: Callable[[bool], None]  # whether the cancel was accepted


class GoalTicket(Protocol):
    """A dispatched goal."""

    def cancel(self) -> None:
        """Request cancellation; the answer arrives through ``cancel_response``."""
        ...


class CommandTransport(Protocol):
    """Sends native commands to the gripper command gateway."""

    def readiness(self) -> str:
        """Return why the gateway cannot take a goal now ('' if it can)."""
        ...

    def dispatch(self, command: NativeCommand, callbacks: GoalCallbacks) -> GoalTicket:
        """Send ``command``; never block."""
        ...


class CommandResolver(Protocol):
    """Turns a requested command into a resolved, validated native command."""

    def resolve(self, command: GraspCommand) -> ResolvedCommand:
        """Return the resolved command; raise OperationRefusedError if it is invalid."""
        ...


class SessionCommand:
    """A command dispatched by a session (a ``CommandHandle``)."""

    def __init__(
        self,
        resolved: ResolvedCommand,
        on_done: Callable[[SessionCommand], None],
        on_cancel: Callable[[SessionCommand], None] | None = None,
    ) -> None:
        """Track ``resolved`` until it ends."""
        self.resolved = resolved
        self._on_cancel = on_cancel
        self.started = Stamp.now()
        self._lock = threading.Lock()
        self._result: CommandResult | None = None
        self._callbacks: list[Callable[[CommandResult], None]] = []
        self._ticket: GoalTicket | None = None
        self._on_done = on_done
        self.accepted_at: Stamp | None = None
        self.cancel_requested = False
        self.cancel_acknowledged: bool | None = None
        self.deadlines: CommandDeadlines | None = None
        self.notes: list[str] = []  # deadline and transport events, kept in the result
        # An interrupted command's result, waiting for its motion to be verified.
        self.settling: CommandResult | None = None
        self.settle_deadline = 0.0

    @property
    def command_id(self) -> str:
        """Return the command's identifier."""
        return self.resolved.command_id

    @property
    def operation(self) -> Operation:
        """Return the operation."""
        return self.resolved.request.operation

    def done(self) -> bool:
        """Return whether the command has a terminal result."""
        return self._result is not None

    @property
    def goal_id(self) -> str:
        """Return the gateway goal's id once the transport knows it ('' before)."""
        return str(getattr(self._ticket, 'goal_id', '') or '')

    def result(self) -> CommandResult | None:
        """Return the terminal result, or None while active."""
        return self._result

    def cancel(self) -> None:
        """Request cancellation of the dispatched goal."""
        with self._lock:
            if self._result is not None or self.cancel_requested:
                return
            self.cancel_requested = True
            ticket = self._ticket
        if self._on_cancel is not None:
            self._on_cancel(self)
        if ticket is not None:
            ticket.cancel()

    def add_done_callback(self, callback: Callable[[CommandResult], None]) -> None:
        """Call ``callback`` with the result once the command ends."""
        with self._lock:
            if self._result is None:
                self._callbacks.append(callback)
                return
            result = self._result
        callback(result)

    def attach(self, ticket: GoalTicket) -> None:
        """Record the transport's ticket (a cancel requested before is sent now)."""
        with self._lock:
            self._ticket = ticket
            pending = self.cancel_requested and self._result is None
        if pending:
            ticket.cancel()

    def finish(self, result: CommandResult) -> bool:
        """Set the terminal result once; return False if it was already set."""
        with self._lock:
            if self._result is not None:
                return False
            self._result = result
            callbacks, self._callbacks = self._callbacks, []
        self._on_done(self)
        for callback in callbacks:
            callback(result)
        return True


class GripperSession:
    """One gripper and backend, used through ``GripperProtocol``."""

    _ids = itertools.count(1)

    def __init__(
        self,
        adapter: GripperAdapter,
        transport: CommandTransport,
        observations: ObservationSource,
        resolver: CommandResolver,
        session_id: str | None = None,
        budget: CommandBudget | None = None,
        clock: Callable[[], float] = time.monotonic,
        motion: MotionSettings | None = None,
    ) -> None:
        """Bind the adapter, transport, observation source and resolver."""
        self.budget = budget or CommandBudget()
        self.motion = MotionMonitor(motion)
        self.clock = clock  # monotonic seconds, for deadlines only
        self.adapter = adapter
        self.transport = transport
        self.observation_source = observations
        self.resolver = resolver
        self.session_id = session_id or f'{adapter.capabilities.gripper_id}-{next(self._ids)}'
        self._capabilities = ApplicationCapabilities.from_adapter(adapter)
        self._lock = threading.Lock()
        self._active: SessionCommand | None = None
        self._counter = itertools.count(1)
        self.state = SessionStateMachine()
        # A grasp may be holding an object: only an explicit release is
        # accepted until one succeeds. Not a verified hold (HOLDING).
        self.engaged = False
        # The last grasp, if it succeeded and no command was submitted since:
        # its target is still commanded (the retained phase of effort
        # adjustment, grasping_control.application.effort). Not a hold.
        self.retained: SessionCommand | None = None

    # -- GripperProtocol ----------------------------------------------------

    def get_capabilities(self) -> ApplicationCapabilities:
        """Return what this gripper and backend support."""
        return self._capabilities

    def get_observations(self) -> ObservationSnapshot:
        """Return the latest observation with its validity."""
        sample = self.observation_source.latest()
        observation = self.adapter.observe(sample, self.observation_source.now())
        return ObservationSnapshot(observation, self.adapter.backend, Stamp.now())

    def open(  # noqa: A003, RUF100 (the specified operation name)
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Move to an opening (default: the widest)."""
        return self.submit(self.command(Operation.OPEN, aperture_m, speed, effort, timeout_s))

    def move(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Move to an aperture."""
        return self.submit(self.command(Operation.MOVE, aperture_m, speed, effort, timeout_s))

    def grasp(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Close towards an aperture to grip an object (an attempt)."""
        return self.submit(self.command(Operation.GRASP, aperture_m, speed, effort, timeout_s))

    def release(
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Explicitly open to let go of an object (default: the widest opening)."""
        return self.submit(self.command(Operation.RELEASE, aperture_m, speed, effort, timeout_s))

    def hold(self, timeout_s: float | None = None) -> CommandHandle:
        """Maintain a validated grip: refused unless the profile supports it."""
        return self.submit(self.command(Operation.HOLD, None, None, None, timeout_s))

    def stop(self) -> CommandHandle:
        """Cease commanded motion: refused unless the profile supports it."""
        return self.submit(self.command(Operation.STOP, None, None, None, None))

    # -- execution ----------------------------------------------------------

    @property
    def active(self) -> SessionCommand | None:
        """Return the command executing now, if any."""
        return self._active

    def recover(self, reason: str) -> None:
        """
        Leave RECOVERY_REQUIRED explicitly; raise NotReadyError if not safe.

        Requires a ready controller and fingers verified stationary from
        current aperture observations (see ``motion``). Recovery never
        commands motion and never releases: ``engaged`` is kept, so a
        possibly held object still needs an explicit release.
        """
        if self.state.state is not SessionState.RECOVERY_REQUIRED:
            raise StateError(f'nothing to recover: session is {self.state.state.value}')
        issue = self.transport.readiness()
        if not issue:
            motion, why = self.motion.disposition(self.get_observations())
            if motion is not MotionDisposition.STATIONARY:
                issue = f'fingers not verified stationary ({motion.value}: {why})'
        if issue:
            raise NotReadyError(f'cannot recover: {issue}', None)
        self.state.fire(SessionEvent.RECOVERED, reason)

    def command(
        self,
        operation: Operation,
        aperture_m: float | None,
        speed: NativeParameter | None,
        effort: NativeParameter | None,
        timeout_s: float | None,
        profile_id: str | None = None,
    ) -> GraspCommand:
        """Return a new command of this session."""
        return GraspCommand(
            f'{self.session_id}-{next(self._counter)}',
            operation,
            self.adapter.capabilities.gripper_id,
            self.adapter.backend,
            aperture_m,
            speed,
            effort,
            timeout_s,
            profile_id,
        )

    def submit(self, command: GraspCommand) -> CommandHandle:
        """Validate and dispatch ``command``; raise OperationRefusedError if refused."""
        with self._lock:
            state = self.state.state
            if state is SessionState.RECOVERY_REQUIRED:
                reason = f'recovery required: {self.state.recovery_reason}'
                raise RecoveryRequiredError(reason, _rejected(command, reason, 'RECOVERY'))
            if not self.state.can(SessionEvent.SUBMIT):
                active = self._active.command_id if self._active else 'none'
                reason = f'session is {state.value} (active command {active})'
                raise BusyError(reason, _rejected(command, reason, 'BUSY'))
            self.state.fire(SessionEvent.SUBMIT, command.command_id)
            self.retained = None
        try:
            resolved = self._validate(command)
        except OperationRefusedError as refused:
            self.state.fire(SessionEvent.REFUSED, str(refused))
            raise
        handle = SessionCommand(resolved, self._finished, self._cancel_requested)
        handle.deadlines = CommandDeadlines(self.budget, resolved.timeout_s, self.clock())
        with self._lock:
            self._active = handle
            self.state.fire(SessionEvent.DISPATCHED, command.command_id)
        handle.attach(self.transport.dispatch(resolved.native, self._callbacks(handle)))
        return handle

    def _validate(self, command: GraspCommand) -> ResolvedCommand:
        support = self._capabilities.operations[command.operation]
        if not support.supported:
            hint = ''
            if command.operation is Operation.STOP:
                hint = ' (to end the active command, cancel its handle: not a stop)'
            raise UnsupportedOperationError(
                f'{command.operation.value} is not supported: {support.reason}{hint}',
                _rejected(command, support.reason, 'UNSUPPORTED'),
            )
        if self.engaged and command.operation is not Operation.RELEASE:
            reason = 'a grasp may be holding an object: release it explicitly first'
            raise GripEngagedError(reason, _rejected(command, reason, 'ENGAGED'))
        resolved = self.resolver.resolve(command)
        issue = self.transport.readiness()
        if not issue:
            # Without a current aperture the motion could never be verified.
            aperture = self.get_observations().observation['aperture']
            if not aperture.current:
                issue = (
                    f'no current aperture observation ({aperture.status.value}: {aperture.reason})'
                )
        if issue:
            raise NotReadyError(issue, _rejected(command, issue, 'NOT_READY'))
        return resolved

    def poll(self) -> None:
        """
        Check the active command's deadlines; call periodically (never blocks).

        Records the aperture for motion verification. At the command's
        execution deadline its cancellation is requested (once); a cancel
        that is refused or not acknowledged within its bound is recorded.
        A command with no terminal response within its bound ends UNKNOWN,
        which leaves the session in RECOVERY_REQUIRED. An overdue
        acceptance is recorded; the command keeps waiting for a response.
        """
        self.motion.add(self.get_observations())
        handle = self._active
        if handle is None or handle.deadlines is None or handle.done():
            return
        if handle.settling is not None:
            self._settle(handle)
            return
        deadlines, now = handle.deadlines, self.clock()
        if deadlines.acceptance_overdue(now) and not deadlines.late_acceptance:
            _note(handle, f'no acceptance within {self.budget.acceptance_s:g} s')
        if (
            deadlines.accepted is not None
            and deadlines.execution_expired(now)
            and not handle.cancel_requested
        ):
            _note(handle, f'execution deadline expired ({deadlines.timeout_s:g} s): cancelling')
            handle.cancel()
        if deadlines.cancel_expired(now) and handle.cancel_acknowledged is None:
            _note(handle, f'cancel not acknowledged within {self.budget.cancel_s:g} s')
        if deadlines.response_expired(now):
            unanswered = handle.accepted_at is None
            what = 'acceptance or rejection' if unanswered else 'terminal response'
            reason = f'no {what} within {deadlines.response - deadlines.dispatched:g} s'
            classified = classify_execution(
                ExecutionEvidence(
                    accepted=not unanswered,
                    deadline_expired=True,
                    communication_failure=reason,
                    acceptance_unanswered=unanswered,
                    cancel_requested=handle.cancel_requested,
                )
            )
            handle.finish(self._result(handle, classified.status, classified.reason))

    def _settle(self, handle: SessionCommand) -> None:
        """Finish an interrupted command once its motion is verified, or its bound passes."""
        result = handle.settling
        assert result is not None
        snapshot = self.get_observations()
        motion, why = self.motion.disposition(snapshot)
        expired = self.clock() > handle.settle_deadline
        if motion is MotionDisposition.STATIONARY or expired:
            errors = result.errors
            if motion is not MotionDisposition.STATIONARY:
                errors = (
                    *errors,
                    f'fingers not verified stationary within {self.budget.settle_s:g} s: {why}',
                )
            handle.finish(
                replace(
                    result,
                    motion=motion,
                    final_observation=snapshot,
                    finished=Stamp.now(),
                    errors=errors,
                )
            )

    def _cancel_requested(self, handle: SessionCommand) -> None:
        if handle.deadlines is not None:
            handle.deadlines.request_cancel(self.clock())
        with self._lock:
            if self._active is handle and self.state.can(SessionEvent.CANCEL_REQUESTED):
                self.state.fire(SessionEvent.CANCEL_REQUESTED, handle.command_id)

    def _finished(self, handle: SessionCommand) -> None:
        result = handle.result()
        assert result is not None
        with self._lock:
            if self._active is handle:
                self._active = None
            operation = handle.operation
            if operation is Operation.GRASP and result.status is not ExecutionStatus.REJECTED:
                self.engaged = True
                if result.status is ExecutionStatus.SUCCEEDED:
                    self.retained = handle
            elif operation is Operation.RELEASE and result.status is ExecutionStatus.SUCCEEDED:
                self.engaged = False
            unresolved = _unresolved(result)
            if unresolved:
                self.state.fire(SessionEvent.UNRESOLVED, unresolved)
            else:
                self.state.fire(SessionEvent.RESOLVED, result.status.value)

    def _callbacks(self, handle: SessionCommand) -> GoalCallbacks:
        def accepted() -> None:
            handle.accepted_at = Stamp.now()
            deadlines = handle.deadlines
            if deadlines is not None:
                now = self.clock()
                deadlines.accept(now)
                if deadlines.late_acceptance:
                    delay = now - deadlines.dispatched
                    handle.notes.append(
                        f'accepted late: {delay:.3f} s after dispatch '
                        f'(budget {self.budget.acceptance_s:g} s)'
                    )

        def rejected(reason: str) -> None:
            handle.finish(self._result(handle, ExecutionStatus.REJECTED, reason))

        def finished(response: GatewayResponse) -> None:
            classified = classify_execution(
                ExecutionEvidence(
                    accepted=handle.accepted_at is not None,
                    action_status=response.action_status,
                    gateway_outcome=response.gateway_outcome,
                    detail=response.detail,
                    cancel_requested=handle.cancel_requested,
                    deadline_expired=self._expired(handle, response.received),
                )
            )
            result = replace(
                self._result(handle, classified.status, classified.reason),
                action_status=response.action_status,
                gateway_outcome=response.gateway_outcome,
                reached_goal=response.reached_goal,
                stalled=response.stalled,
                late=classified.late,
            )
            if _interrupted(result) and result.motion is not MotionDisposition.STATIONARY:
                # Terminated, but the fingers may still be settling: verify first.
                handle.settling = result
                handle.settle_deadline = self.clock() + self.budget.settle_s
                return
            handle.finish(result)

        def failed(reason: str) -> None:
            classified = classify_execution(
                ExecutionEvidence(
                    accepted=handle.accepted_at is not None,
                    rejected_reason=reason,
                    communication_failure=reason,
                    acceptance_unanswered=handle.accepted_at is None,
                )
            )
            handle.finish(self._result(handle, classified.status, classified.reason))

        def cancel_response(accepted_cancel: bool) -> None:
            handle.cancel_acknowledged = accepted_cancel
            if not accepted_cancel:
                _note(handle, 'the gateway refused the cancel request')

        return GoalCallbacks(accepted, rejected, finished, failed, cancel_response)

    def _expired(self, handle: SessionCommand, at: float | None = None) -> bool:
        deadlines = handle.deadlines
        now = self.clock() if at is None else at
        return deadlines is not None and deadlines.execution_expired(now)

    def _result(
        self, handle: SessionCommand, status: ExecutionStatus, reason: str
    ) -> CommandResult:
        accepted = handle.accepted_at is not None and status is not ExecutionStatus.REJECTED
        snapshot = self.get_observations()
        motion, _ = self.motion.disposition(snapshot)
        return CommandResult(
            handle.command_id,
            handle.resolved.request,
            status,
            handle.resolved,
            accepted=accepted,
            reason=reason,
            errors=tuple(handle.notes),
            started=handle.started,
            accepted_at=handle.accepted_at if accepted else None,
            finished=Stamp.now(),
            cancel_requested=handle.cancel_requested,
            cancel_acknowledged=handle.cancel_acknowledged if handle.cancel_requested else None,
            final_observation=snapshot,
            motion=motion,
        )


def _note(handle: SessionCommand, note: str) -> None:
    if note not in handle.notes:
        handle.notes.append(note)


INTERRUPTED = (ExecutionStatus.CANCELED, ExecutionStatus.TIMEOUT)


def _interrupted(result: CommandResult) -> bool:
    """Return whether ``result`` ended a goal before it finished on its own."""
    return result.status in INTERRUPTED or result.cancel_requested


def _unresolved(result: CommandResult) -> str:
    """Return why ``result`` leaves execution unresolved ('' if it does not)."""
    if result.status is ExecutionStatus.UNKNOWN:
        return result.reason
    if _interrupted(result) and result.motion is not MotionDisposition.STATIONARY:
        return (
            f'{result.status.value} without fingers verified stationary '
            f'(motion {result.motion.value})'
        )
    return ''


def _rejected(command: GraspCommand, reason: str, code: str) -> CommandResult:
    return CommandResult(
        command.command_id,
        command,
        ExecutionStatus.REJECTED,
        reason=reason,
        errors=(f'{code}: {reason}',),
    )


__all__ = [
    'CommandResolver',
    'CommandTransport',
    'GatewayResponse',
    'GoalCallbacks',
    'GoalTicket',
    'GripperSession',
    'ObservationSource',
    'OperationRefusedError',
    'SessionCommand',
]

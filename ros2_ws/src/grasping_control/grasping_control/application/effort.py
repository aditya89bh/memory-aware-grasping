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
Effort adjustment from the application: only for the session's own grasp.

An ``EffortAdjuster`` is the only way a policy changes the effort limit of
a grasp in progress. It never touches the PID or its parameters: it sends
an ``EffortAdjustmentRequest`` to the gateway (``EffortTransport``), which
remains the command authority and decides again (grasping_control.adjustment).

The adjuster first checks, on the application side, that the request is
bound to the session's authorised grasp:

- the named command is the session's executing GRASP, accepted by the
  gateway and not being cancelled (phase ``active``), or the session's last
  grasp, which succeeded with no command submitted since (phase
  ``retained``: its target is still commanded; not a verified hold);
- the session is not in recovery, and no other command (a release, a
  cancellation in progress, a conflicting command) is executing;
- the effort is the gripper's native effort quantity (N for the Franka
  hand's tendon force limit, N*m for the Robotiq driver torque limit);
- no other adjustment is in flight.

Refusals raise the protocol's errors before anything is sent. Every request
and its answer are kept in ``records``. An acknowledgment says the limit
was set: not the force, the grip or retention.

Deadlines (04B C09): ``poll`` ends a request that has no answer within its
deadline as ``not_applied``. The gateway may still set that limit, so the
command's limit is then unknown, and further adjustments of it are refused
(NotReadyError), until a late answer arrives: an applied late answer makes
its limit known again; others leave it unknown. Late answers are kept in
``late``.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
import itertools
import threading
import time
from typing import Protocol

from grasping_control.adjustment import (
    Code,
    EFFORT_UNITS,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
    Phase,
)
from grasping_control.application.protocol import (
    BusyError,
    InvalidCommandError,
    NotReadyError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    ExecutionStatus,
    NativeParameter,
    Operation,
    Stamp,
)
from grasping_control.application.session import GripperSession, SessionCommand
from grasping_control.application.state import SessionState


class EffortTransport(Protocol):
    """Sends adjustment requests to the gateway (never blocks)."""

    def adjust(
        self,
        request: EffortAdjustmentRequest,
        done: Callable[[EffortAdjustmentResult], None],
    ) -> None:
        """Send ``request``; call ``done`` once with the answer (or a failure)."""
        ...


@dataclass(frozen=True)
class AdjustmentRecord:
    """One adjustment request, as sent, and its answer."""

    request: EffortAdjustmentRequest
    phase: Phase  # as the application judged it
    sent: Stamp
    result: EffortAdjustmentResult | None = None
    answered: Stamp | None = None

    @property
    def pending(self) -> bool:
        """Return whether no answer arrived yet."""
        return self.result is None

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        result = self.result
        return {
            'adjustment_id': self.request.adjustment_id,
            'command_id': self.request.command_id,
            'owner_goal_id': self.request.owner_goal_id,
            'unit': self.request.unit,
            'requested_effort': self.request.requested_effort,
            'expected_effort': self.request.expected_effort,
            'deadline_s': self.request.deadline_s,
            'phase': self.phase.value,
            'sent_monotonic': self.sent.monotonic,
            'sent_wall': self.sent.wall,
            'answered_monotonic': None if self.answered is None else self.answered.monotonic,
            'code': None if result is None else result.code.value,
            'applied': None if result is None else result.applied,
            'message': None if result is None else result.message,
            'previous_effort': None if result is None else result.previous_effort,
            'applied_effort': None if result is None else result.applied_effort,
            'gateway_phase': None
            if result is None or result.phase is None
            else result.phase.value,
            'sim_stamp': None if result is None else result.sim_stamp,
            'gateway_latency_s': None if result is None else result.latency_s,
        }


class EffortAdjuster:
    """Effort adjustment of one session's grasp, through the gateway."""

    _ids = itertools.count(1)

    def __init__(
        self,
        session: GripperSession,
        transport: EffortTransport,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """Bind ``session`` (its grasp) and the gateway ``transport``; deadlines on ``clock``."""
        self.session = session
        self.transport = transport
        self._clock = clock
        self._deadlines: dict[str, float] = {}
        self._lock = threading.Lock()
        self.records: list[AdjustmentRecord] = []
        self.late: list[tuple[AdjustmentRecord, EffortAdjustmentResult]] = []
        self._unknown: dict[str, str] = {}  # command id -> adjustment id that left it unknown
        self._callbacks: dict[str, Callable[[AdjustmentRecord], None] | None] = {}
        support = session.get_capabilities().parameters.get('effort')
        self.semantic = None if support is None else support.semantic
        self.unit = None if support is None else support.unit

    @property
    def in_flight(self) -> AdjustmentRecord | None:
        """Return the adjustment waiting for its answer, if any."""
        return next((r for r in self.records if r.pending), None)

    def current_effort(self, command_id: str) -> float | None:
        """
        Return the limit last acknowledged for ``command_id`` (else the command's own).

        None if it is not known: no such command, or an adjustment whose
        deadline passed without an answer.
        """
        if command_id in self._unknown:
            return None
        for record in reversed(self.records):
            result = record.result
            if record.request.command_id == command_id and result is not None and result.applied:
                return result.applied_effort
        handle = self._handle(command_id)
        if handle is None:
            return None
        effort = handle.resolved.native.effort
        return effort

    def request(
        self,
        command_id: str,
        effort: NativeParameter,
        deadline_s: float,
        on_result: Callable[[AdjustmentRecord], None] | None = None,
    ) -> AdjustmentRecord:
        """
        Ask the gateway to set ``command_id``'s effort limit to ``effort``.

        Raise UnsupportedOperationError, InvalidCommandError, BusyError,
        RecoveryRequiredError or NotReadyError if the request is not bound to
        the session's authorised grasp; nothing is sent then. Otherwise
        return the pending record; ``on_result`` is called with the answered
        record (never with a force or a grip).
        """
        gripper = self.session.adapter.capabilities.gripper_id
        if self.semantic is None or self.unit is None:
            raise UnsupportedOperationError(
                f'{gripper} ({self.session.adapter.backend}) has no effort input'
            )
        if effort.quantity != self.semantic or effort.unit != self.unit:
            raise InvalidCommandError(
                f'effort must be {self.semantic} in {self.unit}, got {effort.quantity} '
                f'in {effort.unit}'
            )
        if EFFORT_UNITS.get(gripper, self.unit) != self.unit:
            raise InvalidCommandError(f'{gripper} effort is not in {EFFORT_UNITS[gripper]}')
        with self._lock:
            phase, handle = self._bound(command_id)
            pending = self.in_flight
            if pending is not None:
                raise BusyError(
                    f'adjustment {pending.request.adjustment_id} is waiting for its answer'
                )
            expected = self.current_effort(command_id)
            if expected is None:
                raise NotReadyError(f'the effort limit of {command_id} is not known')
            request = EffortAdjustmentRequest(
                f'{command_id}-adjust-{next(self._ids)}',
                handle.goal_id,
                command_id,
                self.session.adapter.joint,
                self.unit,
                effort.value,
                expected,
                deadline_s,
            )
            problems = request.problems()
            if problems:
                raise InvalidCommandError('; '.join(problems))
            record = AdjustmentRecord(request, phase, Stamp.now())
            self.records.append(record)
            self._callbacks[request.adjustment_id] = on_result
            self._deadlines[request.adjustment_id] = self._clock() + deadline_s
        done = _Done(self, record)
        self.transport.adjust(request, done)
        return record

    def _bound(self, command_id: str) -> tuple[Phase, SessionCommand]:
        """Return the phase and handle of the session's grasp ``command_id``, or raise."""
        session = self.session
        if session.state.state is SessionState.RECOVERY_REQUIRED:
            raise RecoveryRequiredError(f'recovery required: {session.state.recovery_reason}')
        active = session.active
        if active is not None:
            if active.command_id != command_id:
                raise BusyError(
                    f'{active.operation.value} {active.command_id} is executing, '
                    f'not the grasp {command_id}'
                )
            if active.operation is not Operation.GRASP:
                raise InvalidCommandError(
                    f'{command_id} is a {active.operation.value}, not a grasp'
                )
            if active.cancel_requested or active.settling is not None:
                raise BusyError(f'the cancellation of {command_id} is unresolved')
            if active.accepted_at is None or not active.goal_id:
                raise NotReadyError(f'{command_id} is not accepted by the gateway yet')
            return Phase.ACTIVE, active
        retained = session.retained
        if retained is not None and retained.command_id == command_id:
            result = retained.result()
            if result is None or result.status is not ExecutionStatus.SUCCEEDED:
                raise InvalidCommandError(f'{command_id} did not succeed')
            if not session.engaged or not retained.goal_id:
                raise InvalidCommandError(f'{command_id} is not retained')
            return Phase.RETAINED, retained
        raise InvalidCommandError(
            f'{command_id} is neither the executing grasp nor the retained last grasp'
        )

    def _handle(self, command_id: str) -> SessionCommand | None:
        for handle in (self.session.active, self.session.retained):
            if handle is not None and handle.command_id == command_id:
                return handle
        return None

    def answer(self, record: AdjustmentRecord, result: EffortAdjustmentResult) -> AdjustmentRecord:
        """
        Record ``result`` for ``record`` once; return the answered record.

        The request's ``on_result`` is called with the first answer only. An
        answer after the deadline (``poll``) is kept in ``late``; if it says
        the limit was set, the command's limit is known again.
        """
        callback = None
        with self._lock:
            index = next(
                (i for i, r in enumerate(self.records) if r.request == record.request), None
            )
            if index is None:
                return record
            existing = self.records[index]
            if existing.pending:
                existing = replace(existing, result=result, answered=Stamp.now())
                self.records[index] = existing
                callback = self._callbacks.pop(record.request.adjustment_id, None)
            elif existing.result is not None and existing.result.code is Code.DEADLINE_EXPIRED:
                self.late.append((existing, result))
                command = existing.request.command_id
                if result.applied and self._unknown.get(command) == result.adjustment_id:
                    del self._unknown[command]
                    existing = replace(existing, result=result)
                    self.records[index] = existing
        if callback is not None:
            callback(existing)
        return existing

    def poll(self, now: float | None = None) -> AdjustmentRecord | None:
        """
        End the in-flight request if its deadline has passed (monotonic ``now``).

        Returns the record ended as ``deadline_expired`` (its callback is
        called with it), else None. The command's limit is unknown afterwards.
        """
        moment = self._clock() if now is None else now
        with self._lock:
            index = next((i for i, r in enumerate(self.records) if r.pending), None)
            if index is None:
                return None
            record = self.records[index]
            request = record.request
            if moment < self._deadlines[request.adjustment_id]:
                return None
            result = EffortAdjustmentResult(
                request.adjustment_id,
                Code.DEADLINE_EXPIRED,
                f'no answer within {request.deadline_s} s; the limit may still be set',
            )
            expired = replace(record, result=result, answered=Stamp.now())
            self.records[index] = expired
            self._unknown[request.command_id] = request.adjustment_id
            callback = self._callbacks.pop(request.adjustment_id, None)
        if callback is not None:
            callback(expired)
        return expired


@dataclass
class _Done:
    """Delivers the transport's answer once."""

    adjuster: EffortAdjuster
    record: AdjustmentRecord

    def __call__(self, result: EffortAdjustmentResult) -> None:
        self.adjuster.answer(self.record, result)


def failure(request: EffortAdjustmentRequest, reason: str) -> EffortAdjustmentResult:
    """Return the answer for a request the gateway never answered."""
    return EffortAdjustmentResult(request.adjustment_id, Code.NOT_APPLIED, reason)

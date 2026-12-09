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
The operating state of a gripper session (not the result of a command).

================  ==========================================================
State             Meaning
================  ==========================================================
IDLE              no command active; a new command may be validated
VALIDATING        a command is being resolved and checked
EXECUTING         a command was dispatched to the gateway
HOLDING           a verified hold is active (only where hold is validated;
                  no current backend enters it)
CANCEL_PENDING    cancellation was requested; awaiting the terminal response
RECOVERY_REQUIRED a command ended unresolved (no reliable terminal status or
                  motion disposition); new commands are refused until an
                  explicit recovery succeeds
================  ==========================================================

Only the transitions in ``TRANSITIONS`` are allowed; anything else raises
``StateError``. One command at a time: a command can only start from IDLE
(or HOLDING, to release), so a second command is never an implicit
preemption. Terminal command statuses (``ExecutionStatus``) are separate:
a TIMEOUT result can leave the session IDLE (resolved) or in
RECOVERY_REQUIRED (unresolved).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import threading

from grasping_control.application.records import Stamp


class SessionState(Enum):
    """Operating states (see the module table)."""

    IDLE = 'idle'
    VALIDATING = 'validating'
    EXECUTING = 'executing'
    HOLDING = 'holding'
    CANCEL_PENDING = 'cancel_pending'
    RECOVERY_REQUIRED = 'recovery_required'


class SessionEvent(Enum):
    """What happened."""

    SUBMIT = 'submit'  # a command was submitted
    REFUSED = 'refused'  # it was refused before dispatch
    DISPATCHED = 'dispatched'  # it was sent to the gateway
    CANCEL_REQUESTED = 'cancel_requested'
    RESOLVED = 'resolved'  # the command ended with a reliable status and disposition
    UNRESOLVED = 'unresolved'  # it ended without one
    HOLD_VERIFIED = 'hold_verified'  # a validated hold took effect (unused today)
    RECOVERED = 'recovered'  # explicit recovery succeeded


S, E = SessionState, SessionEvent
TRANSITIONS: dict[tuple[SessionState, SessionEvent], SessionState] = {
    (S.IDLE, E.SUBMIT): S.VALIDATING,
    (S.HOLDING, E.SUBMIT): S.VALIDATING,
    (S.VALIDATING, E.REFUSED): S.IDLE,
    (S.VALIDATING, E.DISPATCHED): S.EXECUTING,
    (S.EXECUTING, E.CANCEL_REQUESTED): S.CANCEL_PENDING,
    (S.EXECUTING, E.RESOLVED): S.IDLE,
    (S.EXECUTING, E.HOLD_VERIFIED): S.HOLDING,
    (S.EXECUTING, E.UNRESOLVED): S.RECOVERY_REQUIRED,
    (S.CANCEL_PENDING, E.RESOLVED): S.IDLE,
    (S.CANCEL_PENDING, E.UNRESOLVED): S.RECOVERY_REQUIRED,
    (S.RECOVERY_REQUIRED, E.RECOVERED): S.IDLE,
}
del S, E


class StateError(RuntimeError):
    """A transition that the state machine does not allow."""


@dataclass(frozen=True)
class Transition:
    """One recorded transition."""

    stamp: Stamp
    source: SessionState
    event: SessionEvent
    target: SessionState
    reason: str = ''


class SessionStateMachine:
    """Thread-safe session state with its transition history."""

    def __init__(self) -> None:
        """Start in IDLE."""
        self._lock = threading.Lock()
        self._state = SessionState.IDLE
        self.history: list[Transition] = []
        self.recovery_reason = ''

    @property
    def state(self) -> SessionState:
        """Return the current state."""
        return self._state

    def can(self, event: SessionEvent) -> bool:
        """Return whether ``event`` is allowed now."""
        return (self._state, event) in TRANSITIONS

    def fire(self, event: SessionEvent, reason: str = '') -> SessionState:
        """Apply ``event``; raise StateError if it is not allowed now."""
        with self._lock:
            target = TRANSITIONS.get((self._state, event))
            if target is None:
                raise StateError(f'{event.value} is not allowed in {self._state.value}')
            self.history.append(Transition(Stamp.now(), self._state, event, target, reason))
            self._state = target
            if target is SessionState.RECOVERY_REQUIRED:
                self.recovery_reason = reason
            elif target is SessionState.IDLE:
                self.recovery_reason = ''
            return target

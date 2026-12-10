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
The adaptive controller's state machine (04B C14).

Deterministic: a transition is allowed or refused by the table below
alone, and every transition is kept with its reason and the stamp of the
observation (or answer) that caused it.

==================  ============================================================
State               Meaning
==================  ============================================================
INITIALISING        checking capabilities and the configuration; nothing moved
OPENING             the opening command executes
APPROACHING         a closing command executes in free motion (a second one may
                    follow only after the first reached its target in free
                    motion: the speed change)
POTENTIAL_CONTACT   the closing stopped short of its target and of the closed
                    stop; waiting for the command to end and the fingers to
                    settle (no new trajectory)
OBSERVING           fingers settled; the last target stays commanded; the trial's
                    own observations are watched over the window
ADJUSTING           one effort adjustment is waiting for the gateway's answer
COMPLETED           the trial ended as specified (including stops that left
                    nothing unresolved)
RECOVERY_REQUIRED   the trial ended with something an operator must resolve: an
                    unresolved execution, a communication failure (effort limit
                    unknown), a potential object loss, unusable observations or
                    an exceeded duration; the grip is kept, nothing is released
                    or re-grasped
==================  ============================================================
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum


class AdaptiveState(Enum):
    """The adaptive controller's states."""

    INITIALISING = 'initialising'
    OPENING = 'opening'
    APPROACHING = 'approaching'
    POTENTIAL_CONTACT = 'potential_contact'
    OBSERVING = 'observing'
    ADJUSTING = 'adjusting'
    COMPLETED = 'completed'
    RECOVERY_REQUIRED = 'recovery_required'


class Termination(Enum):
    """Why a trial ended."""

    WINDOW_ELAPSED = 'window_elapsed'  # observed over the whole window
    NO_CONTACT = 'no_contact'  # closed to the target or the closed stop: an empty closure
    # Touched during the free-motion approach (wider than declared): no grasp
    # is started under load; the fingers stay where the move stopped.
    CONTACT_DURING_APPROACH = 'contact_during_approach'
    NOT_RUN = 'not_run'  # refused before any motion
    UNSUPPORTED = 'unsupported'  # the gripper or backend lacks an operation
    COMMAND_FAILED = 'command_failed'  # a command did not complete; nothing unresolved
    EXECUTION_UNRESOLVED = 'execution_unresolved'  # the session requires recovery
    COMMUNICATION_FAILURE = 'communication_failure'  # an adjustment went unanswered
    INVALID_OBSERVATIONS = 'invalid_observations'  # too many invalid or stale samples
    POTENTIAL_LOSS = 'potential_loss'  # closing motion after the fingers settled
    MAX_DURATION = 'max_duration'  # the trial's duration bound passed


TERMINAL = (AdaptiveState.COMPLETED, AdaptiveState.RECOVERY_REQUIRED)
_END = {AdaptiveState.COMPLETED, AdaptiveState.RECOVERY_REQUIRED}
TRANSITIONS: dict[AdaptiveState, frozenset[AdaptiveState]] = {
    AdaptiveState.INITIALISING: frozenset({AdaptiveState.OPENING, *_END}),
    AdaptiveState.OPENING: frozenset({AdaptiveState.APPROACHING, *_END}),
    AdaptiveState.APPROACHING: frozenset(
        {AdaptiveState.APPROACHING, AdaptiveState.POTENTIAL_CONTACT, *_END}
    ),
    AdaptiveState.POTENTIAL_CONTACT: frozenset({AdaptiveState.OBSERVING, *_END}),
    AdaptiveState.OBSERVING: frozenset({AdaptiveState.ADJUSTING, *_END}),
    AdaptiveState.ADJUSTING: frozenset({AdaptiveState.OBSERVING, *_END}),
    AdaptiveState.COMPLETED: frozenset(),
    AdaptiveState.RECOVERY_REQUIRED: frozenset(),
}
# Terminations that leave something for an operator to resolve.
RECOVERY = frozenset(
    {
        Termination.EXECUTION_UNRESOLVED,
        Termination.COMMUNICATION_FAILURE,
        Termination.INVALID_OBSERVATIONS,
        Termination.POTENTIAL_LOSS,
        Termination.MAX_DURATION,
    }
)


class TransitionError(RuntimeError):
    """A transition the table does not allow."""


@dataclass(frozen=True)
class Transition:
    """One state change, with what caused it."""

    source: AdaptiveState
    target: AdaptiveState
    reason: str
    stamp: float | None  # simulation time of the observation or answer that caused it
    monotonic: float  # application clock

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        return {
            'from': self.source.value,
            'to': self.target.value,
            'reason': self.reason,
            'stamp': self.stamp,
            'monotonic': self.monotonic,
        }


@dataclass
class AdaptiveStateMachine:
    """The current state, its history and, once ended, the termination."""

    state: AdaptiveState = AdaptiveState.INITIALISING
    history: list[Transition] = field(default_factory=list)
    termination: Termination | None = None

    @property
    def ended(self) -> bool:
        """Return whether the trial reached a terminal state."""
        return self.state in TERMINAL

    def to(
        self, target: AdaptiveState, reason: str, stamp: float | None, monotonic: float
    ) -> Transition:
        """Move to ``target``; raise TransitionError if the table forbids it."""
        if target in TERMINAL:
            raise TransitionError('use end() to reach a terminal state')
        return self._move(target, reason, stamp, monotonic)

    def end(
        self, termination: Termination, reason: str, stamp: float | None, monotonic: float
    ) -> Transition:
        """End the trial: RECOVERY_REQUIRED for unresolved terminations, else COMPLETED."""
        target = (
            AdaptiveState.RECOVERY_REQUIRED if termination in RECOVERY else AdaptiveState.COMPLETED
        )
        transition = self._move(target, f'{termination.value}: {reason}', stamp, monotonic)
        self.termination = termination
        return transition

    def _move(
        self, target: AdaptiveState, reason: str, stamp: float | None, monotonic: float
    ) -> Transition:
        if target not in TRANSITIONS[self.state]:
            raise TransitionError(f'{self.state.value} -> {target.value} is not allowed')
        transition = Transition(self.state, target, reason, stamp, monotonic)
        self.history.append(transition)
        self.state = target
        return transition

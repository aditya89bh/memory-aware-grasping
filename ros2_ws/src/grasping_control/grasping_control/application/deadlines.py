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
Bounded command execution: monotonic deadlines for each phase of a goal.

=================  ===========================================================
Phase              Bound
=================  ===========================================================
acceptance         the gateway accepts or rejects within ``acceptance_s`` of
                   dispatch; a later acceptance is recorded as late
execution          the command's own ``timeout_s`` from acceptance (resolved
                   within the gateway's execution timeout)
terminal response  the gateway enforces its own execution timeout
                   (``gateway_execution_s``, a node parameter, not per goal);
                   a terminal response is expected within that plus
                   ``response_margin_s`` of acceptance (or of the acceptance
                   bound); without one the command ends UNKNOWN
cancel             a cancel request is acknowledged within ``cancel_s``
settle             after an interrupted command's terminal response, the
                   fingers are verified stationary within ``settle_s``, or
                   the command ends with its motion unverified
=================  ===========================================================

Times are ``time.monotonic()`` seconds (or an injected monotonic clock),
never wall time. A response after its bound is kept and marked late: a late
success is never reported as on time. Nothing here blocks or sleeps: the
host polls (``GripperSession.poll``) from a timer, never inside a callback
wait.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from grasping_control.application.resolution import GATEWAY_EXECUTION_TIMEOUT


@dataclass(frozen=True)
class CommandBudget:
    """The time budgets of one command, in seconds."""

    acceptance_s: float = 2.0
    cancel_s: float = 2.0
    response_margin_s: float = 2.0
    gateway_execution_s: float = GATEWAY_EXECUTION_TIMEOUT
    settle_s: float = 1.0

    def __post_init__(self) -> None:
        """Reject budgets that are not positive and finite."""
        for name in (
            'acceptance_s',
            'cancel_s',
            'response_margin_s',
            'gateway_execution_s',
            'settle_s',
        ):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be positive and finite, not {value!r}')


class CommandDeadlines:
    """The deadlines of one dispatched command (monotonic seconds)."""

    def __init__(self, budget: CommandBudget, timeout_s: float, dispatched: float) -> None:
        """Start the acceptance bound at ``dispatched``."""
        self.budget = budget
        self.timeout_s = timeout_s
        self.dispatched = dispatched
        self.acceptance = dispatched + budget.acceptance_s
        self.accepted: float | None = None
        self.execution: float | None = None
        self.response = self.acceptance + budget.gateway_execution_s + budget.response_margin_s
        self.cancel: float | None = None
        self.late_acceptance = False

    def accept(self, now: float) -> None:
        """Record acceptance at ``now``; start the execution and response bounds."""
        self.accepted = now
        self.late_acceptance = now > self.acceptance
        self.execution = now + self.timeout_s
        self.response = now + self.budget.gateway_execution_s + self.budget.response_margin_s

    def request_cancel(self, now: float) -> None:
        """Start the cancel acknowledgement bound (once)."""
        if self.cancel is None:
            self.cancel = now + self.budget.cancel_s

    def acceptance_overdue(self, now: float) -> bool:
        """Return whether no acceptance arrived within its bound."""
        return self.accepted is None and now > self.acceptance

    def execution_expired(self, now: float) -> bool:
        """Return whether the command's own deadline has passed (or acceptance was late)."""
        if self.late_acceptance:
            return True
        return self.execution is not None and now > self.execution

    def response_expired(self, now: float) -> bool:
        """Return whether no terminal response can be expected any more."""
        return now > self.response

    def cancel_expired(self, now: float) -> bool:
        """Return whether a requested cancel went unacknowledged past its bound."""
        return self.cancel is not None and now > self.cancel

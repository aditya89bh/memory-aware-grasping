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
Test doubles of the session's transport and observation source.

For tests only: a transport that records goals and lets the test answer
them, and an observation source with a settable joint state and clock.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from grasping_control.adapters.common import JointSample, NativeCommand
from grasping_control.application.session import GatewayResponse, GoalCallbacks


@dataclass
class FakeTicket:
    """A dispatched goal; counts cancel requests."""

    cancels: int = 0

    def cancel(self) -> None:
        """Count the request."""
        self.cancels += 1


@dataclass
class SentGoal:
    """A goal the fake transport received."""

    command: NativeCommand
    callbacks: GoalCallbacks
    ticket: FakeTicket

    def succeed(self, reached: bool = True, stalled: bool = False) -> None:
        """Accept the goal and report success."""
        self.callbacks.accepted()
        self.callbacks.finished(GatewayResponse(4, reached, stalled, None, 'succeeded'))


@dataclass
class FakeTransport:
    """Records goals; ``issue`` makes it not ready."""

    issue: str = ''
    sent: list[SentGoal] = field(default_factory=list)

    def readiness(self) -> str:
        """Return the configured readiness issue."""
        return self.issue

    def dispatch(self, command: NativeCommand, callbacks: GoalCallbacks) -> FakeTicket:
        """Record the goal."""
        ticket = FakeTicket()
        self.sent.append(SentGoal(command, callbacks, ticket))
        return ticket


@dataclass
class FakeObservations:
    """A settable joint state and ROS clock."""

    sample: JointSample | None = None
    time: float = 0.0

    def latest(self) -> JointSample | None:
        """Return the joint state."""
        return self.sample

    def now(self) -> float:
        """Return the clock."""
        return self.time

    def set_positions(self, names: tuple[str, ...], positions: tuple[float, ...]) -> None:
        """Publish a fresh joint state at the current time."""
        self.sample = JointSample(self.time, names, positions)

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
them, an observation source with a settable joint state and clock, and a
deterministic simulated gripper that answers goals at once (no physics).
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

from grasping_control.adapters.common import JointSample, NativeCommand
from grasping_control.adjustment import (
    Code,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
    Phase,
)
from grasping_control.application.session import GatewayResponse, GoalCallbacks


@dataclass
class FakeTicket:
    """A dispatched goal; counts cancel requests."""

    cancels: int = 0
    goal_id: str = ''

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
        ticket = FakeTicket(goal_id=f'goal{len(self.sent) + 1:04d}')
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


@dataclass
class SimulatedGripper(FakeTransport):
    """
    Answers each goal at once, like the gateway's trajectory backend would.

    The fingers move to the target, or stop at ``object_width_m`` when
    closing past an object (a stall: SUCCEEDED with ``stalled`` and not
    ``reached_goal``, the gateway's answer for a settled stall). The
    joint state is published at the observation source's clock. ``script``
    entries, popped one per goal, replace the default answer: each returns
    True if it answered (or deliberately left) the goal. Gripper-specific
    mappings are given by the caller.
    """

    observations: FakeObservations = field(default_factory=FakeObservations)
    aperture_of: Callable[[float], float] = lambda native: native  # native position -> m
    joint_state: Callable[[float], tuple[tuple[str, ...], tuple[float, ...]]] = lambda a: (
        ('joint',),
        (a,),
    )
    object_width_m: float | None = None
    aperture_m: float = 0.0
    script: list[Callable[[SentGoal], bool]] = field(default_factory=list)

    def publish(self) -> None:
        """Publish the current aperture as a fresh joint state."""
        names, positions = self.joint_state(self.aperture_m)
        self.observations.set_positions(names, positions)

    def advance(self, dt: float) -> None:
        """Let ``dt`` seconds pass; the joint state keeps being published."""
        self.observations.time += dt
        self.publish()

    def dispatch(self, command: NativeCommand, callbacks: GoalCallbacks) -> FakeTicket:
        """Record the goal and answer it (or let the script answer it)."""
        ticket = super().dispatch(command, callbacks)
        goal = self.sent[-1]
        if self.script and self.script.pop(0)(goal):
            return ticket
        self.move(goal)
        return ticket

    def move(self, goal: SentGoal) -> None:
        """Answer ``goal`` as the trajectory backend would."""
        goal.callbacks.accepted()
        target = self.aperture_of(goal.command.position)
        width = self.object_width_m
        if width is not None and target < width <= self.aperture_m:
            self.aperture_m = width
            self.advance(0.5)
            measured = self.joint_state(width)[1][0]  # the gateway returns the measured position
            goal.callbacks.finished(GatewayResponse(4, False, True, measured, 'succeeded'))
            return
        self.aperture_m = target
        self.advance(0.5)
        goal.callbacks.finished(
            GatewayResponse(4, True, False, goal.command.position, 'succeeded')
        )


@dataclass
class FakeEffortTransport:
    """
    Records effort adjustments (``EffortTransport``); answers them if ``auto``.

    The automatic answer applies the request to the goal it names, as the
    gateway would when its arbiter allows it; ``answer`` answers a pending
    request with any code.
    """

    auto: bool = True
    pending: list[tuple[EffortAdjustmentRequest, Callable[[EffortAdjustmentResult], None]]] = (
        field(default_factory=list)
    )
    requests: list[EffortAdjustmentRequest] = field(default_factory=list)

    def adjust(
        self,
        request: EffortAdjustmentRequest,
        done: Callable[[EffortAdjustmentResult], None],
    ) -> None:
        """Record ``request``; answer it at once if ``auto``."""
        self.requests.append(request)
        self.pending.append((request, done))
        if self.auto:
            self.answer(Code.APPLIED)

    def answer(
        self, code: Code, message: str = '', phase: Phase = Phase.ACTIVE, latency_s: float = 0.004
    ) -> None:
        """Answer the oldest pending request with ``code``."""
        request, done = self.pending.pop(0)
        applied = code is Code.APPLIED
        done(
            EffortAdjustmentResult(
                request.adjustment_id,
                code,
                message
                or (
                    'effort limit set; the actual force is not measured' if applied else code.value
                ),
                request.owner_goal_id,
                phase,
                request.expected_effort,
                request.requested_effort if applied else request.expected_effort,
                latency_s=latency_s,
            )
        )

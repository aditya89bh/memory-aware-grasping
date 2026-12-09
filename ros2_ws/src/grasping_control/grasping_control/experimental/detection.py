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
Object-contact estimates from finger motion and the issued command (experimental).

Hardware-equivalent in kind, not in implementation: the Robotiq 2F-85
firmware reports ``gOBJ`` from the fingers stopping before the requested
position; the Franka hand reports no continuous detection (its grasp
result judges the final width against the command's epsilon window). These
detectors use only what an application has: stamped joint positions and
the command it issued (start, target, reference speed), all in native
units. ``closing_sign`` is +1 when closing increases the position (Robotiq
driver) and -1 when it decreases it (Franka finger).

A stall is not an object. Fingers that stop at their closed stop, against
each other, look exactly like fingers stopped by an object; ``at_closed_stop``
separates them only by position, which fails for objects thinner than the
stop tolerance. A dropped object is visible only if the fingers move
afterwards.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum


@dataclass(frozen=True)
class Command:
    """A motion command as issued, in native units."""

    stamp: float  # s, when the motion was commanded (sample clock)
    start: float  # position when commanded
    target: float
    speed: float  # reference speed, positive
    closing_sign: float  # +1 if closing increases the position, -1 otherwise

    def reference(self, stamp: float) -> float:
        """Return the nominal reference ramp at ``stamp`` (start to target at ``speed``)."""
        travel = abs(self.target - self.start)
        done = min(max(stamp - self.stamp, 0.0) * self.speed, travel)
        return self.start + done * (1.0 if self.target >= self.start else -1.0)

    def remaining(self, position: float) -> float:
        """Return how far ``position`` still is from the target, in the closing direction."""
        return (self.target - position) * self.closing_sign


class StallDetector:
    """
    Contact when the fingers stop short of the target.

    Stopped: the position changed by at most ``motion_tolerance`` over the
    last ``window_s``, after having moved by more than that since the
    command (so a slow start is not a stall). Short of the target: still
    more than ``target_tolerance`` from it. The gateway's ``stalled`` flag
    uses the same idea at the end of a goal.
    """

    def __init__(
        self, command: Command, motion_tolerance: float, window_s: float, target_tolerance: float
    ) -> None:
        """Watch ``command``'s motion."""
        self.command = command
        self.motion_tolerance = motion_tolerance
        self.window_s = window_s
        self.target_tolerance = target_tolerance
        self._samples: deque[tuple[float, float]] = deque()
        self._moved = False

    def update(self, stamp: float, position: float) -> bool:
        """Add a sample; return whether contact is detected at it."""
        if self._samples and stamp <= self._samples[-1][0]:
            return False
        self._samples.append((stamp, position))
        if abs(position - self.command.start) > self.motion_tolerance:
            self._moved = True
        while self._samples[0][0] < stamp - self.window_s - 1e-9:
            self._samples.popleft()
        if not self._moved or self._samples[0][0] > stamp - self.window_s + 1e-9:
            return False  # the window is not yet covered
        values = [p for _, p in self._samples]
        stopped = max(values) - min(values) <= self.motion_tolerance
        return stopped and self.command.remaining(position) > self.target_tolerance


class VelocityDropDetector:
    """
    Contact when the estimated closing speed falls below a fraction of the reference.

    Fed with velocity estimates (velocity.py). Armed once the closing speed
    has exceeded ``fraction`` of the reference speed; fires when it falls
    below that fraction while the target is still more than
    ``target_tolerance`` away.
    """

    def __init__(self, command: Command, fraction: float, target_tolerance: float) -> None:
        """Watch ``command``'s motion."""
        self.command = command
        self.fraction = fraction
        self.target_tolerance = target_tolerance
        self._armed = False

    def update(self, position: float, velocity: float | None) -> bool:
        """Add an estimate; return whether contact is detected at it."""
        if velocity is None:
            return False
        closing = velocity * self.command.closing_sign
        threshold = self.fraction * self.command.speed
        if closing > threshold:
            self._armed = True
            return False
        return self._armed and self.command.remaining(position) > self.target_tolerance


class RampLagDetector:
    """
    Contact when the fingers lag the nominal reference ramp by more than ``lag``.

    The application knows its command, so it can compute the reference ramp
    the controller follows; free motion tracks it with a small lag, an
    object stops the fingers while the ramp goes on. Only valid while the
    controller follows that ramp (the trajectory backend).
    """

    def __init__(self, command: Command, lag: float) -> None:
        """Watch ``command``'s motion."""
        self.command = command
        self.lag = lag

    def update(self, stamp: float, position: float) -> bool:
        """Add a sample; return whether contact is detected at it."""
        behind = (self.command.reference(stamp) - position) * self.command.closing_sign
        return behind > self.lag


def at_closed_stop(position: float, closed: float, closing_sign: float, tolerance: float) -> bool:
    """Return whether ``position`` is within ``tolerance`` of the closed stop, or past it."""
    return (closed - position) * closing_sign <= tolerance


class ObjectStatus(Enum):
    """A Robotiq gOBJ-like status, estimated from motion."""

    MOVING = 'moving'  # gOBJ 0: fingers in motion
    CONTACT_OPENING = 'contact_opening'  # gOBJ 1: stopped by contact while opening
    CONTACT_CLOSING = 'contact_closing'  # gOBJ 2: stopped by contact while closing
    AT_REQUESTED = 'at_requested'  # gOBJ 3: at the requested position (no object, or lost)


def object_status(
    command: Command, position: float, stopped: bool, target_tolerance: float
) -> ObjectStatus:
    """
    Return the gOBJ-like status for the latest sample.

    ``stopped`` comes from a stall test (StallDetector without the target
    condition). Like the firmware, it cannot tell an object from a jam, and
    reports AT_REQUESTED for an empty closure and after an object is lost.
    A position at or past the target, in the commanded direction, is at the
    requested position: only stopping short of it is contact. (Past the
    target is reachable in simulation through a soft joint limit, as after
    a Franka object loss; observation validity flags it as out of range.)
    """
    if not stopped:
        return ObjectStatus.MOVING
    direction = 1.0 if command.target >= command.start else -1.0
    if (command.target - position) * direction <= target_tolerance:
        return ObjectStatus.AT_REQUESTED
    closing = (command.target - command.start) * command.closing_sign > 0.0
    return ObjectStatus.CONTACT_CLOSING if closing else ObjectStatus.CONTACT_OPENING


def franka_grasp_window(
    width: float, expected_width: float, epsilon_inner: float, epsilon_outer: float
) -> bool:
    """
    Return whether ``width`` lies in the Franka grasp window.

    The libfranka grasp command succeeds if the final width is within
    ``expected_width - epsilon_inner`` and ``expected_width + epsilon_outer``
    (to verify against the driver version). The application must state the
    expected width; it does not measure it.
    """
    return expected_width - epsilon_inner <= width <= expected_width + epsilon_outer

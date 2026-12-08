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
Reference ramps and completion checks for the trajectory backend.

The gateway turns a position command with a speed limit into a
joint_trajectory_controller goal: one point at the target, reached after
|target - start| / speed. After the ramp, the measured position decides
whether the command was reached or stalled (grasping_control.limits.Completion).
This module has no ROS dependency.
"""

from __future__ import annotations

from collections.abc import Sequence
from enum import Enum

from grasping_control.limits import Completion

MIN_RAMP_DURATION = 0.01  # s: one controller cycle


class Settled(Enum):
    """How a ramped command ended."""

    REACHED = 'reached'
    STALLED = 'stalled'


def ramp_duration(start: float, target: float, speed: float) -> float:
    """Return the time (s) for the reference to go from ``start`` to ``target``."""
    if speed <= 0.0:
        raise ValueError(f'speed must be positive, got {speed}')
    return max(abs(target - start) / speed, MIN_RAMP_DURATION)


def settled(
    samples: Sequence[tuple[float, float]], target: float, completion: Completion
) -> Settled | None:
    """
    Return whether the joint reached or stalled, or None if still moving.

    ``samples`` are (time, position) pairs in time order, in simulation time,
    taken after the reference ramp ended. A stall needs at least
    ``stall_timeout`` of samples.
    """
    if not samples:
        return None
    last_time, last_position = samples[-1]
    if abs(last_position - target) <= completion.goal_tolerance:
        return Settled.REACHED
    window_start = last_time - completion.stall_timeout
    if samples[0][0] > window_start:
        return None
    window = [position for time, position in samples if time >= window_start]
    travel = max(window) - min(window)
    if travel <= completion.stall_velocity_threshold * completion.stall_timeout:
        return Settled.STALLED
    return None

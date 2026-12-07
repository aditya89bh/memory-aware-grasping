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

"""Unit tests of grasping_control.trajectory."""

from grasping_control.limits import Completion
from grasping_control.trajectory import MIN_RAMP_DURATION, ramp_duration, Settled, settled
import pytest

COMPLETION = Completion(goal_tolerance=0.002, stall_velocity_threshold=0.001, stall_timeout=1.0)


@pytest.mark.parametrize(
    ('start', 'target', 'speed', 'duration'),
    [
        (0.04, 0.0, 0.02, 2.0),
        (0.0, 0.04, 0.1, 0.4),
        (0.4, 0.8, 0.5, 0.8),
        (0.02, 0.02, 0.05, MIN_RAMP_DURATION),  # no motion: one cycle
    ],
)
def test_ramp_duration(start: float, target: float, speed: float, duration: float) -> None:
    assert ramp_duration(start, target, speed) == pytest.approx(duration)


@pytest.mark.parametrize('speed', [0.0, -0.1])
def test_ramp_needs_a_positive_speed(speed: float) -> None:
    with pytest.raises(ValueError, match='positive'):
        ramp_duration(0.0, 0.04, speed)


def samples(positions: list[float], period: float = 0.01) -> list[tuple[float, float]]:
    return [(index * period, position) for index, position in enumerate(positions)]


def test_reached_within_tolerance() -> None:
    assert settled(samples([0.01, 0.0015]), 0.0, COMPLETION) is Settled.REACHED
    assert settled(samples([0.002]), 0.0, COMPLETION) is Settled.REACHED


def test_moving_is_not_settled() -> None:
    moving = [0.04 - 0.0001 * index for index in range(150)]
    assert settled(samples(moving), 0.0, COMPLETION) is None


def test_stall_needs_the_full_window() -> None:
    blocked = [0.015] * 50  # 0.5 s of samples
    assert settled(samples(blocked), 0.0, COMPLETION) is None
    assert settled(samples([0.015] * 101), 0.0, COMPLETION) is Settled.STALLED


def test_slow_creep_below_the_threshold_is_a_stall() -> None:
    # 0.5 mm/s < 1 mm/s threshold over 1 s.
    creep = [0.015 - 0.000005 * index for index in range(101)]
    assert settled(samples(creep), 0.0, COMPLETION) is Settled.STALLED


def test_no_samples() -> None:
    assert settled([], 0.0, COMPLETION) is None

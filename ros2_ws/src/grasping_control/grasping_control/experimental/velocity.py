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
Joint-velocity estimation from stamped positions (experimental, offline).

Neither stock gripper reports a finger velocity, so it must be estimated
from the position samples the application receives. Three estimators, each
fed one sample at a time and returning the estimate at that sample's stamp
(None until it has enough samples):

- ``FiniteDifference``: the difference of the last two samples;
- ``WindowRegression``: the least-squares slope over the last ``window_s``;
- ``LowPass``: finite differences through a first-order low-pass filter of
  time constant ``time_constant_s`` (exact discretisation for uneven steps).

Samples whose stamp does not increase are ignored (repeated or reordered
messages), never divided by. ``quantize`` emulates a position resolution for
sensitivity studies; the Robotiq's 256 counts over the stroke are an
arithmetic figure, not a calibrated one.
"""

from __future__ import annotations

from collections import deque
import math


def quantize(position: float, resolution: float) -> float:
    """Return ``position`` rounded to a multiple of ``resolution`` (0: unchanged)."""
    if resolution <= 0.0:
        return position
    return round(position / resolution) * resolution


class FiniteDifference:
    """Velocity as the difference of the last two samples."""

    def __init__(self) -> None:
        """Start without samples."""
        self._last: tuple[float, float] | None = None

    def update(self, stamp: float, position: float) -> float | None:
        """Add a sample; return the estimate, or None."""
        last = self._last
        if last is not None and stamp <= last[0]:
            return None
        self._last = (stamp, position)
        if last is None:
            return None
        return (position - last[1]) / (stamp - last[0])


class WindowRegression:
    """Velocity as the least-squares slope of the samples within ``window_s``."""

    def __init__(self, window_s: float) -> None:
        """Use the samples of the last ``window_s`` seconds (at least two)."""
        if not window_s > 0.0:
            raise ValueError(f'window_s must be positive, got {window_s}')
        self.window_s = window_s
        self._samples: deque[tuple[float, float]] = deque()

    def update(self, stamp: float, position: float) -> float | None:
        """Add a sample; return the estimate, or None."""
        if self._samples and stamp <= self._samples[-1][0]:
            return None
        self._samples.append((stamp, position))
        while self._samples[0][0] < stamp - self.window_s - 1e-9:
            self._samples.popleft()
        if len(self._samples) < 2:
            return None
        count = len(self._samples)
        mean_t = sum(t for t, _ in self._samples) / count
        mean_p = sum(p for _, p in self._samples) / count
        spread = sum((t - mean_t) ** 2 for t, _ in self._samples)
        covariance = sum((t - mean_t) * (p - mean_p) for t, p in self._samples)
        return covariance / spread


class LowPass:
    """Finite differences filtered by a first-order low-pass of ``time_constant_s``."""

    def __init__(self, time_constant_s: float) -> None:
        """Filter with time constant ``time_constant_s``."""
        if not time_constant_s > 0.0:
            raise ValueError(f'time_constant_s must be positive, got {time_constant_s}')
        self.time_constant_s = time_constant_s
        self._difference = FiniteDifference()
        self._stamp: float | None = None
        self._value: float | None = None

    def update(self, stamp: float, position: float) -> float | None:
        """Add a sample; return the estimate, or None."""
        raw = self._difference.update(stamp, position)
        if raw is None:
            if self._stamp is None:
                self._stamp = stamp
            return None
        if self._value is None or self._stamp is None:
            self._value = raw
        else:
            alpha = 1.0 - math.exp(-(stamp - self._stamp) / self.time_constant_s)
            self._value += alpha * (raw - self._value)
        self._stamp = stamp
        return self._value

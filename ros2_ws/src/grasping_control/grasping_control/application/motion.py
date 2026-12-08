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
Whether the fingers are verified stationary, from the observed aperture.

No backend reports finger velocity to the application, so motion is judged
from a short history of current aperture readings (measured or, for the
Robotiq, estimated from the measured driver angle): STATIONARY when the
readings over at least ``window_s`` stay within ``tolerance_m``, MOVING
when they do not, UNKNOWN when the history is too short or not current.
Only fresh joint states with distinct stamps count; nothing is
interpolated or assumed.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from grasping_control.application.records import MotionDisposition, ObservationSnapshot


@dataclass(frozen=True)
class MotionSettings:
    """How stationary is verified."""

    window_s: float = 0.25  # the readings must span at least this long
    tolerance_m: float = 0.0005  # aperture change allowed over the window
    history_s: float = 2.0  # how much history is kept


class MotionMonitor:
    """A short history of current aperture readings."""

    def __init__(self, settings: MotionSettings | None = None) -> None:
        """Start with no history."""
        self.settings = settings or MotionSettings()
        self._samples: deque[tuple[float, float]] = deque()  # (stamp, aperture)

    def add(self, snapshot: ObservationSnapshot) -> None:
        """Record ``snapshot``'s aperture if it is current and new."""
        observation = snapshot.observation
        reading = observation['aperture']
        stamp = observation.stamp
        if not reading.current or reading.value is None or stamp is None:
            return
        if self._samples and stamp <= self._samples[-1][0]:
            return
        self._samples.append((stamp, reading.value))
        while self._samples and self._samples[0][0] < stamp - self.settings.history_s:
            self._samples.popleft()

    def disposition(self, latest: ObservationSnapshot) -> tuple[MotionDisposition, str]:
        """Return the disposition at ``latest`` (which must be current) and why."""
        self.add(latest)
        stamp = latest.observation.stamp
        if not latest.observation['aperture'].current or stamp is None or not self._samples:
            return MotionDisposition.UNKNOWN, 'no current aperture observation'
        if self._samples[-1][0] != stamp:
            return MotionDisposition.UNKNOWN, 'the latest aperture observation is not current'
        start = stamp - self.settings.window_s
        covered = [s for s in self._samples if s[0] >= start]
        earlier = [s for s in self._samples if s[0] < start]
        if earlier:
            covered.insert(0, earlier[-1])  # the last reading at or before the window start
        if covered[0][0] > start:
            span = stamp - covered[0][0]
            return MotionDisposition.UNKNOWN, (
                f'aperture observed over {span:.3f} s only (< {self.settings.window_s:g} s)'
            )
        values = [value for _, value in covered]
        change = max(values) - min(values)
        if change <= self.settings.tolerance_m:
            return MotionDisposition.STATIONARY, f'aperture within {change * 1000:.2f} mm'
        return MotionDisposition.MOVING, f'aperture changed {change * 1000:.2f} mm'

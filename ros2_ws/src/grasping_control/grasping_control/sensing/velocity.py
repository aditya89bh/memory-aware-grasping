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
Finite-difference joint velocity from timestamped positions (production).

Neither stock gripper reports a finger velocity (04A, signal catalogue),
so it is estimated by the plain, unfiltered finite difference that 04A
recommends, at a configurable sampling rate of 50-100 Hz:

    v = (p[k] - p[k-1]) / (t[k] - t[k-1])

over the simulation-time stamps of the joint states. Each observation fed
to ``VelocityEstimator.update`` returns an estimate whose status says why
it has a value or not:

- ``ESTIMATED``: a value from two valid samples ``spacing_s`` apart;
- ``INSUFFICIENT``: no earlier usable sample (the first one, or after a
  reset);
- ``DUPLICATE``: the same joint state again (same stamp; the application
  polls faster than the topic or a message was repeated): no new value;
- ``SKIPPED``: closer to the last used sample than the sampling period
  allows (decimation of a faster stream): not used;
- ``OUT_OF_ORDER``: stamped before the last used sample: ignored;
- ``GAP``: further from the last used sample than ``max_gap_s`` (missing
  messages or a stalled stream): no value, and the estimator restarts from
  this sample;
- ``INVALID_INPUT``: the observation is not a current measurement (stale,
  out of range, missing or invalid): no value, and the estimator resets.

An estimate is never carried across invalid or missing data, and nothing
is interpolated or invented. Differentiation amplifies quantisation and
noise; the estimate is not filtered (04A: filtering adds delay).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from grasping_control.sensing.observations import PositionObservation

MIN_RATE_HZ = 50.0
MAX_RATE_HZ = 100.0


class VelocityStatus(Enum):
    """Why a velocity estimate has a value, or not."""

    ESTIMATED = 'estimated'
    INSUFFICIENT = 'insufficient'
    DUPLICATE = 'duplicate'
    SKIPPED = 'skipped'
    OUT_OF_ORDER = 'out_of_order'
    GAP = 'gap'
    INVALID_INPUT = 'invalid_input'


@dataclass(frozen=True)
class VelocityConfig:
    """Sampling of the velocity estimate."""

    rate_hz: float = 100.0  # 50-100 Hz: the joint states arrive at 100 Hz in simulation
    max_gap_periods: float = 3.0  # a longer spacing is a gap, not a sample interval
    jitter: float = 0.25  # fraction of a period a sample may arrive early and still be used

    def __post_init__(self) -> None:
        """Keep the rate in the approved range."""
        if not MIN_RATE_HZ <= self.rate_hz <= MAX_RATE_HZ:
            raise ValueError(
                f'rate_hz must be within {MIN_RATE_HZ}-{MAX_RATE_HZ} Hz, got {self.rate_hz}'
            )
        if not (math.isfinite(self.max_gap_periods) and self.max_gap_periods > 1.0):
            raise ValueError('max_gap_periods must be finite and greater than 1')
        if not 0.0 <= self.jitter < 1.0:
            raise ValueError('jitter must be within [0, 1)')

    @property
    def period_s(self) -> float:
        """Return the sampling period."""
        return 1.0 / self.rate_hz

    @property
    def max_gap_s(self) -> float:
        """Return the longest spacing that is still a sample interval."""
        return self.max_gap_periods * self.period_s

    @property
    def min_spacing_s(self) -> float:
        """Return the shortest spacing that is used (the period less the jitter)."""
        return (1.0 - self.jitter) * self.period_s


@dataclass(frozen=True)
class VelocityEstimate:
    """A finite-difference velocity at one observation."""

    stamp: float | None  # s, simulation time of the observation
    unit: str  # the position unit per second
    status: VelocityStatus
    value: float | None = None
    spacing_s: float | None = None  # between the two samples used
    previous_stamp: float | None = None
    reason: str = ''

    def __post_init__(self) -> None:
        """Require a finite value exactly for an estimate, and a reason otherwise."""
        if self.status is VelocityStatus.ESTIMATED:
            if self.value is None or not math.isfinite(self.value) or self.spacing_s is None:
                raise ValueError('an estimate needs a finite value and its spacing')
        elif self.value is not None:
            raise ValueError(f'a {self.status.value} estimate has no value')
        elif not self.reason:
            raise ValueError(f'a {self.status.value} estimate needs a reason')

    @property
    def valid(self) -> bool:
        """Return whether there is a value."""
        return self.status is VelocityStatus.ESTIMATED

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record of the estimate."""
        return {
            'stamp': self.stamp,
            'unit': self.unit,
            'status': self.status.value,
            'value': self.value,
            'spacing_s': self.spacing_s,
            'previous_stamp': self.previous_stamp,
            'reason': self.reason,
            'method': 'finite_difference',
        }


class VelocityEstimator:
    """Finite-difference velocity of one joint, one observation at a time."""

    def __init__(self, config: VelocityConfig | None = None) -> None:
        """Start without samples."""
        self.config = config or VelocityConfig()
        self._last: tuple[float, float] | None = None  # (stamp, position) of the last used sample

    def reset(self) -> None:
        """Forget the last sample."""
        self._last = None

    def update(self, observation: PositionObservation) -> VelocityEstimate:
        """Add an observation; return the estimate at it."""
        unit = f'{observation.unit}/s'
        stamp = observation.stamp
        if not observation.valid or observation.value is None or stamp is None:
            self._last = None
            reason = f'position {observation.status.value}: {observation.reason}'.rstrip(': ')
            return VelocityEstimate(stamp, unit, VelocityStatus.INVALID_INPUT, reason=reason)
        position = observation.value
        last = self._last
        if last is None:
            self._last = (stamp, position)
            return VelocityEstimate(
                stamp, unit, VelocityStatus.INSUFFICIENT, reason='no earlier valid sample'
            )
        spacing = stamp - last[0]
        if spacing == 0.0:
            return VelocityEstimate(
                stamp,
                unit,
                VelocityStatus.DUPLICATE,
                previous_stamp=last[0],
                reason='the same joint state as the last sample',
            )
        if spacing < 0.0:
            return VelocityEstimate(
                stamp,
                unit,
                VelocityStatus.OUT_OF_ORDER,
                previous_stamp=last[0],
                reason=f'stamped {-spacing:.4f} s before the last sample',
            )
        if spacing < self.config.min_spacing_s:
            return VelocityEstimate(
                stamp,
                unit,
                VelocityStatus.SKIPPED,
                spacing_s=spacing,
                previous_stamp=last[0],
                reason=f'{spacing:.4f} s after the last sample (rate {self.config.rate_hz} Hz)',
            )
        self._last = (stamp, position)
        if spacing > self.config.max_gap_s:
            return VelocityEstimate(
                stamp,
                unit,
                VelocityStatus.GAP,
                spacing_s=spacing,
                previous_stamp=last[0],
                reason=f'{spacing:.4f} s since the last sample (> {self.config.max_gap_s:.4f} s)',
            )
        return VelocityEstimate(
            stamp,
            unit,
            VelocityStatus.ESTIMATED,
            (position - last[1]) / spacing,
            spacing,
            last[0],
        )

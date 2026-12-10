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
Test helpers: synthetic position observation streams (tests only).

Streams are built from the calibration, never from a simulator: the
helpers only shape a position profile (free closing, a stall on an object,
an empty closure to the stop, an object loss) and wrap it as the adapter
would report it, optionally with quantisation, delays and gaps.
"""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from dataclasses import replace

from grasping_control.adapters.common import ReadingStatus
from grasping_control.application.records import Stamp
from grasping_control.sensing.calibration import SensingCalibration
from grasping_control.sensing.observations import PositionObservation

REASONS = {
    ReadingStatus.STALE: 'the joint state is old',
    ReadingStatus.OUT_OF_RANGE: 'beyond the joint range',
    ReadingStatus.MISSING: 'no joint state received',
    ReadingStatus.INVALID: 'position is nan',
}


def observation(
    calibration: SensingCalibration,
    position: float | None,
    stamp: float | None,
    status: ReadingStatus = ReadingStatus.MEASURED,
    received: float | None = None,
) -> PositionObservation:
    """Return an observation as the adapter would report it."""
    has_value = status in (
        ReadingStatus.MEASURED,
        ReadingStatus.STALE,
        ReadingStatus.OUT_OF_RANGE,
    )
    at = stamp if received is None else received
    return PositionObservation(
        calibration.gripper_id,
        'trajectory',
        calibration.joint,
        calibration.unit,
        stamp,
        0.0,
        Stamp(0.0 if at is None else at, 1.7e9),
        status,
        position if has_value else None,
        REASONS.get(status, ''),
        calibration_version=calibration.version,
    )


def quantize(position: float, resolution: float) -> float:
    """Return ``position`` rounded to a multiple of ``resolution``."""
    return round(position / resolution) * resolution


def closing_profile(
    calibration: SensingCalibration,
    start: float,
    speed: float,
    stop_at: float,
    duration_s: float,
    rate_hz: float = 100.0,
    after: Sequence[float] = (),
) -> list[tuple[float, float]]:
    """
    Return (time, position) samples closing from ``start`` at ``speed``.

    The fingers stop at ``stop_at`` (an object or the closed stop) and stay
    there until ``duration_s``; ``after`` lists positions to append, one
    per period (for example an object loss).
    """
    period = 1.0 / rate_hz
    samples = []
    count = int(round(duration_s * rate_hz))
    travel = abs(stop_at - start)
    for k in range(count + 1):
        t = k * period
        done = min(speed * t, travel)
        samples.append((t, start + calibration.closing_sign * done))
    for k, position in enumerate(after, start=count + 1):
        samples.append((k * period, position))
    return samples


def stream(
    calibration: SensingCalibration,
    samples: Sequence[tuple[float, float]],
    resolution: float = 0.0,
    t0: float = 10.0,
) -> Iterator[PositionObservation]:
    """Yield measured observations of ``samples`` (optionally quantised)."""
    for t, position in samples:
        value = quantize(position, resolution) if resolution > 0.0 else position
        yield observation(calibration, value, t0 + t)


def with_status(obs: PositionObservation, status: ReadingStatus) -> PositionObservation:
    """Return ``obs`` with another validity (keeping its raw value where one is kept)."""
    keeps = status in (ReadingStatus.STALE, ReadingStatus.OUT_OF_RANGE, ReadingStatus.MEASURED)
    return replace(
        obs, status=status, raw=obs.raw if keeps else None, reason=REASONS.get(status, '')
    )

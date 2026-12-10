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
"""Finite-difference velocity: sampling rate, duplicates, gaps, invalid input (04B C02)."""

from pathlib import Path

from grasping_control.adapters.common import ReadingStatus
from grasping_control.sensing.calibration import load_calibrations, SensingCalibration
from grasping_control.sensing.testing import closing_profile, observation, stream, with_status
from grasping_control.sensing.velocity import (
    VelocityConfig,
    VelocityEstimate,
    VelocityEstimator,
    VelocityStatus,
)
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CALIBRATIONS = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
FRANKA = CALIBRATIONS['franka_hand']
ROBOTIQ = CALIBRATIONS['robotiq_2f85']


def _run(estimator: VelocityEstimator, observations: object) -> list[VelocityEstimate]:
    return [estimator.update(o) for o in observations]  # type: ignore[attr-defined]


@pytest.mark.parametrize(('calibration', 'speed'), [(FRANKA, 0.05), (ROBOTIQ, 1.5)])
def test_a_constant_closing_speed_is_recovered(
    calibration: SensingCalibration, speed: float
) -> None:
    samples = closing_profile(
        calibration,
        calibration.open_stop,
        speed,
        0.5 * (calibration.open_stop + calibration.closed_stop),
        0.1,
    )
    estimates = _run(VelocityEstimator(), stream(calibration, samples))
    assert estimates[0].status is VelocityStatus.INSUFFICIENT
    for estimate in estimates[1:]:
        assert estimate.valid and estimate.spacing_s == pytest.approx(0.01)
        assert estimate.value == pytest.approx(calibration.closing_sign * speed)
        assert estimate.unit == f'{calibration.unit}/s'
        assert estimate.to_dict()['method'] == 'finite_difference'


def test_the_rate_is_limited_to_50_to_100_hz() -> None:
    for rate in (49.0, 101.0, 20.0):
        with pytest.raises(ValueError, match='rate_hz'):
            VelocityConfig(rate_hz=rate)
    assert VelocityConfig(rate_hz=50.0).period_s == 0.02
    with pytest.raises(ValueError):
        VelocityConfig(max_gap_periods=1.0)
    with pytest.raises(ValueError):
        VelocityConfig(jitter=1.0)


def test_50_hz_decimates_a_100_hz_stream() -> None:
    samples = closing_profile(FRANKA, 0.04, 0.05, 0.0, 0.1)
    estimates = _run(VelocityEstimator(VelocityConfig(rate_hz=50.0)), stream(FRANKA, samples))
    statuses = [e.status for e in estimates]
    assert statuses[:5] == [
        VelocityStatus.INSUFFICIENT,
        VelocityStatus.SKIPPED,
        VelocityStatus.ESTIMATED,
        VelocityStatus.SKIPPED,
        VelocityStatus.ESTIMATED,
    ]
    used = [e for e in estimates if e.valid]
    assert all(e.spacing_s == pytest.approx(0.02) for e in used)
    assert all(e.value == pytest.approx(-0.05) for e in used)


def test_duplicates_and_out_of_order_samples_are_not_differentiated() -> None:
    estimator = VelocityEstimator()
    estimator.update(observation(FRANKA, 0.03, 10.0))
    duplicate = estimator.update(observation(FRANKA, 0.03, 10.0))
    assert duplicate.status is VelocityStatus.DUPLICATE and duplicate.value is None
    late = estimator.update(observation(FRANKA, 0.031, 9.99))
    assert late.status is VelocityStatus.OUT_OF_ORDER
    # The next sample is differentiated against the last *used* one.
    after = estimator.update(observation(FRANKA, 0.0295, 10.01))
    assert after.valid and after.value == pytest.approx(-0.05)
    assert after.previous_stamp == 10.0


def test_a_gap_restarts_the_estimate() -> None:
    estimator = VelocityEstimator()  # max gap 0.03 s at 100 Hz
    estimator.update(observation(ROBOTIQ, 0.2, 10.0))
    assert estimator.update(observation(ROBOTIQ, 0.21, 10.01)).valid
    one_missing = estimator.update(observation(ROBOTIQ, 0.23, 10.03))
    assert one_missing.valid and one_missing.value == pytest.approx(1.0)
    gap = estimator.update(observation(ROBOTIQ, 0.4, 10.2))
    assert gap.status is VelocityStatus.GAP and gap.value is None
    assert gap.spacing_s == pytest.approx(0.17)
    resumed = estimator.update(observation(ROBOTIQ, 0.41, 10.21))
    assert resumed.valid and resumed.previous_stamp == 10.2


@pytest.mark.parametrize(
    'status',
    [
        ReadingStatus.STALE,
        ReadingStatus.OUT_OF_RANGE,
        ReadingStatus.MISSING,
        ReadingStatus.INVALID,
    ],
)
def test_invalid_input_gives_no_estimate_and_resets(status: ReadingStatus) -> None:
    estimator = VelocityEstimator()
    estimator.update(observation(FRANKA, 0.03, 10.0))
    bad = estimator.update(with_status(observation(FRANKA, 0.02, 10.01), status))
    assert bad.status is VelocityStatus.INVALID_INPUT and bad.value is None
    assert status.value in bad.reason
    # Not differentiated across the invalid sample.
    assert estimator.update(observation(FRANKA, 0.0295, 10.02)).status is (
        VelocityStatus.INSUFFICIENT
    )


def test_quantised_positions_give_steps_not_inventions() -> None:
    # Robotiq position echo: 256 counts over the 0.8 rad stroke (arithmetic,
    # not calibrated). Slow motion moves less than a count per sample.
    resolution = 0.8 / 255
    samples = closing_profile(ROBOTIQ, 0.0, 0.1, 0.4, 0.3)
    estimates = _run(VelocityEstimator(), stream(ROBOTIQ, samples, resolution))
    values = sorted({round(e.value, 6) for e in estimates if e.value is not None})
    # Either no change or one count per period: the true 0.1 rad/s is only
    # the average.
    assert values == [0.0, pytest.approx(resolution / 0.01, abs=1e-5)]
    valid = [e.value for e in estimates if e.value is not None]
    assert sum(valid) / len(valid) == pytest.approx(0.1, rel=0.1)


def test_estimates_reject_inconsistent_fields() -> None:
    with pytest.raises(ValueError):
        VelocityEstimate(1.0, 'm/s', VelocityStatus.ESTIMATED, None, 0.01)
    with pytest.raises(ValueError):
        VelocityEstimate(1.0, 'm/s', VelocityStatus.GAP, 0.1)
    with pytest.raises(ValueError):
        VelocityEstimate(1.0, 'm/s', VelocityStatus.GAP)

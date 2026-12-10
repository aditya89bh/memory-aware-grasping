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
"""Potential object loss and indirect retention evidence (04B C04)."""

from collections.abc import Iterable
from pathlib import Path

from grasping_control.adapters.common import ReadingStatus
from grasping_control.sensing.calibration import load_calibrations, SensingCalibration
from grasping_control.sensing.observations import PositionObservation
from grasping_control.sensing.retention import (
    DEFAULT_LOSS,
    LossAssessment,
    LossConfig,
    LossIndicator,
    LossMonitor,
    LossState,
    post_load_retention,
    RetentionAssessment,
    RetentionEvidence,
)
from grasping_control.sensing.testing import observation, quantize, with_status
from grasping_control.sensing.velocity import VelocityEstimator
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CALIBRATIONS = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
FRANKA = CALIBRATIONS['franka_hand']
ROBOTIQ = CALIBRATIONS['robotiq_2f85']
HELD = {'franka_hand': 0.015, 'robotiq_2f85': 0.45}
BOTH = pytest.mark.parametrize('calibration', [FRANKA, ROBOTIQ], ids=lambda c: c.gripper_id)


def _observations(
    calibration: SensingCalibration, positions: Iterable[float], t0: float = 20.0
) -> list[PositionObservation]:
    return [observation(calibration, p, t0 + 0.01 * k) for k, p in enumerate(positions)]


def _monitor(
    calibration: SensingCalibration, observations: list[PositionObservation]
) -> list[LossAssessment]:
    monitor = LossMonitor(
        calibration, HELD[calibration.gripper_id], DEFAULT_LOSS[calibration.gripper_id]
    )
    velocity = VelocityEstimator()
    return [monitor.update(o, velocity.update(o)) for o in observations]


def _yield(calibration: SensingCalibration, amount: float, count: int = 50) -> list[float]:
    # A stable grasp yielding under a load, in the closing direction, then back.
    held = HELD[calibration.gripper_id]
    step = calibration.closing_sign * amount / 10
    return [held + step * min(k, 10, max(20 - k, 0)) for k in range(count)]


@BOTH
def test_a_stable_grasp_under_load_is_consistent_with_retention(
    calibration: SensingCalibration,
) -> None:
    amount = 0.0005 if calibration is FRANKA else 0.023  # the 04A stable maxima
    observations = _observations(calibration, _yield(calibration, amount))
    assessments = _monitor(calibration, observations)
    assert all(a.state is LossState.NOT_INDICATED for a in assessments)
    evidence = post_load_retention(calibration, observations[-10:], load_declared=True)
    assert evidence.evidence is RetentionEvidence.CONSISTENT_WITH_RETENTION
    assert evidence.indirect and not evidence.confirmed
    assert 'not observed' in evidence.reason  # displacement in the hand
    assert evidence.to_dict()['confirmed'] is False


def test_evidence_can_never_be_confirmed() -> None:
    with pytest.raises(ValueError, match='indirect and unconfirmed'):
        RetentionAssessment(RetentionEvidence.CONSISTENT_WITH_RETENTION, 'x', confirmed=True)
    with pytest.raises(ValueError):
        RetentionAssessment(RetentionEvidence.CONSISTENT_WITH_RETENTION, 'x', indirect=False)
    assert {e.value for e in RetentionEvidence} == {
        'consistent_with_retention',
        'consistent_with_loss',
        'unknown',
    }


def test_a_franka_loss_is_seen_before_the_fingers_leave_the_range() -> None:
    # The fingers close at about 1 m/s per finger after a loss (04A) and end
    # past the soft limit, out of range.
    positions = [0.015] * 5 + [0.015 - 0.01 * k for k in range(1, 3)] + [-0.009] * 10
    observations = _observations(FRANKA, positions)
    observations = [
        with_status(o, ReadingStatus.OUT_OF_RANGE) if o.raw == -0.009 else o for o in observations
    ]
    assessments = _monitor(FRANKA, observations)
    loss = next(a for a in assessments if a.state is LossState.POTENTIAL_LOSS)
    assert loss.indicator is LossIndicator.CLOSING_MOTION
    assert loss.stamp == pytest.approx(20.05)
    # Afterwards the readings are out of range: indeterminate, not more loss evidence.
    assert assessments[-1].state is LossState.INDETERMINATE
    assert 'not evidence of a physical failure' in assessments[-1].reason
    assert assessments[-1].first_loss_stamp == loss.stamp
    evidence = post_load_retention(FRANKA, observations[-5:], True, loss.first_loss_stamp)
    assert evidence.evidence is RetentionEvidence.CONSISTENT_WITH_LOSS


def test_a_jump_straight_out_of_range_is_unknown_not_a_loss() -> None:
    observations = _observations(FRANKA, [0.015] * 5 + [-0.009] * 10)
    observations = [
        with_status(o, ReadingStatus.OUT_OF_RANGE) if o.raw == -0.009 else o for o in observations
    ]
    assessments = _monitor(FRANKA, observations)
    assert all(a.state is not LossState.POTENTIAL_LOSS for a in assessments)
    evidence = post_load_retention(FRANKA, observations[-5:], True)
    assert evidence.evidence is RetentionEvidence.UNKNOWN
    assert 'out_of_range' in evidence.reason
    assert evidence.basis_position == -0.009  # the raw value is kept


def test_a_robotiq_loss_ends_at_the_closed_stop() -> None:
    positions = [0.45] * 5 + [0.45 + 0.02 * k for k in range(1, 18)] + [0.789] * 10
    observations = _observations(ROBOTIQ, positions)
    assessments = _monitor(ROBOTIQ, observations)
    loss = next(a for a in assessments if a.state is LossState.POTENTIAL_LOSS)
    assert loss.indicator in (LossIndicator.CLOSING_VELOCITY, LossIndicator.CLOSING_MOTION)
    assert loss.stamp is not None and loss.stamp < 20.0 + 0.1
    assert assessments[-1].indicator is LossIndicator.CLOSED_STOP
    # The window alone also shows it, without the monitor.
    evidence = post_load_retention(ROBOTIQ, observations[-5:], True)
    assert evidence.evidence is RetentionEvidence.CONSISTENT_WITH_LOSS


def test_a_grasp_that_settled_at_the_stop_is_not_a_loss_by_the_stop_rule() -> None:
    # 04A: the 40 mm sphere is pinched at the Robotiq closed stop.
    monitor = LossMonitor(ROBOTIQ, 0.785, DEFAULT_LOSS['robotiq_2f85'])
    assert monitor.reference_at_stop
    assessments = [monitor.update(o) for o in _observations(ROBOTIQ, [0.785, 0.786, 0.787] * 5)]
    assert all(a.state is LossState.NOT_INDICATED for a in assessments)
    # The retention rule still reads the stop as consistent with loss: position
    # cannot tell a pinched object from none (04A: correct for the wrong reason).
    window = _observations(ROBOTIQ, [0.786] * 5)
    assert post_load_retention(ROBOTIQ, window, True).evidence is (
        RetentionEvidence.CONSISTENT_WITH_LOSS
    )


@BOTH
def test_fingers_pushed_open_are_not_a_loss(calibration: SensingCalibration) -> None:
    amount = -0.002 if calibration is FRANKA else -0.2  # opening direction
    observations = _observations(calibration, _yield(calibration, amount))
    assert all(a.state is LossState.NOT_INDICATED for a in _monitor(calibration, observations))


@BOTH
def test_without_a_declared_load_there_is_no_retention_evidence(
    calibration: SensingCalibration,
) -> None:
    observations = _observations(calibration, [HELD[calibration.gripper_id]] * 10)
    evidence = post_load_retention(calibration, observations, load_declared=False)
    assert evidence.evidence is RetentionEvidence.UNKNOWN
    assert 'no load test declared' in evidence.reason


@pytest.mark.parametrize(
    'status',
    [
        ReadingStatus.STALE,
        ReadingStatus.OUT_OF_RANGE,
        ReadingStatus.MISSING,
        ReadingStatus.INVALID,
    ],
)
def test_any_invalid_post_load_observation_leaves_retention_unknown(
    status: ReadingStatus,
) -> None:
    observations = _observations(ROBOTIQ, [0.45] * 10)
    observations[4] = with_status(observations[4], status)
    evidence = post_load_retention(ROBOTIQ, observations, True)
    assert evidence.evidence is RetentionEvidence.UNKNOWN
    assert (evidence.observations, evidence.invalid_observations) == (10, 1)
    assert post_load_retention(ROBOTIQ, [], True).evidence is RetentionEvidence.UNKNOWN


def test_an_invalid_reading_resets_the_velocity_confirmation() -> None:
    monitor = LossMonitor(ROBOTIQ, 0.45, LossConfig(1.0, 0.5, velocity_confirm_samples=2))
    velocity = VelocityEstimator()
    positions = [0.45, 0.46, 0.47, 0.48]
    observations = _observations(ROBOTIQ, positions)
    observations[2] = with_status(observations[2], ReadingStatus.INVALID)
    states = [monitor.update(o, velocity.update(o)).state for o in observations]
    # 1 rad/s twice, but not on consecutive valid estimates.
    assert LossState.POTENTIAL_LOSS not in states


def test_quantised_robotiq_hold_flicker_is_not_a_loss() -> None:
    resolution = 0.8 / 255
    flicker = [
        quantize(0.45 + (resolution * 0.6 if k % 3 else 0.0), resolution) for k in range(60)
    ]
    observations = _observations(ROBOTIQ, flicker)
    assert all(a.state is LossState.NOT_INDICATED for a in _monitor(ROBOTIQ, observations))


def test_delayed_observations_keep_their_joint_state_stamps() -> None:
    positions = [0.45] * 5 + [0.45 + 0.02 * k for k in range(1, 18)]
    observations = [
        observation(ROBOTIQ, p, 20.0 + 0.01 * k, received=20.3 + 0.01 * k)
        for k, p in enumerate(positions)
    ]
    loss = next(a for a in _monitor(ROBOTIQ, observations) if a.state is LossState.POTENTIAL_LOSS)
    assert loss.stamp is not None and loss.stamp < 20.1  # the joint-state time, not receipt


def test_the_loss_config_rejects_unusable_thresholds() -> None:
    with pytest.raises(ValueError):
        LossConfig(0.0, 0.1)
    with pytest.raises(ValueError):
        LossConfig(0.01, 0.1, velocity_confirm_samples=0)
    with pytest.raises(ValueError):
        LossMonitor(FRANKA, float('nan'), DEFAULT_LOSS['franka_hand'])

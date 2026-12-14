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
Tests of the independent retention criterion (05B C07).

The observation streams here are synthetic unit-test fixtures that
exercise the criterion's rules; they are not evidence about the sensor or
about grasping (that is C08's development validation).
"""

from __future__ import annotations

from collections.abc import Callable
import dataclasses
import math
from pathlib import Path
import random

from grasping_control.experimental.outcome import criterion
from grasping_control.experimental.outcome.criterion import (
    assess,
    BeamVerdict,
    CriterionParameters,
    Outcome,
    SensorSpec,
    TaskEvents,
)
from grasping_control.experimental.outcome.observation import SensorObservation, Validity
import pytest

CALIBRATION = 'bench-laser-calibration/1'
U = 7.6e-5  # the sensor model's reported uncertainty
RATE = 100.0
EVENTS = TaskEvents(
    reference_start=0.2,
    reference_end=0.5,
    support_removed=1.5,
    load_start=2.0,
    load_end=3.0,
    trial_end=3.5,
)
SPECS = (
    SensorSpec('bench/franka_hand/laser_bottom', CALIBRATION, 0.05, 0.15),
    SensorSpec('bench/franka_hand/laser_side', CALIBRATION, 0.05, 0.15),
)
REST = {SPECS[0].sensor_id: 0.097, SPECS[1].sensor_id: 0.085}

Profile = Callable[[float], float | Validity]


def _observation(
    sensor_id: str,
    stamp: float,
    sequence: int,
    value: float | Validity,
    calibration: str = CALIBRATION,
) -> SensorObservation:
    if isinstance(value, Validity):
        return SensorObservation(
            stamp,
            sensor_id,
            sequence,
            'distance',
            'm',
            math.nan,
            math.nan,
            value,
            calibration,
            'simulated:test',
        )
    return SensorObservation(
        stamp,
        sensor_id,
        sequence,
        'distance',
        'm',
        value,
        U,
        Validity.VALID,
        calibration,
        'simulated:test',
    )


def _stream(
    profiles: dict[str, Profile], seed: int = 0, end: float = EVENTS.trial_end + 0.1
) -> list[SensorObservation]:
    rng = random.Random(seed)
    observations = []
    for sensor_id, profile in profiles.items():
        for index in range(round(end * RATE)):
            stamp = index / RATE
            value = profile(stamp)
            if not isinstance(value, Validity):
                value += rng.gauss(0.0, 5e-5)
            observations.append(_observation(sensor_id, stamp, index, value))
    return observations


def _still(sensor_id: str, offset: float = 0.0, start: float = 0.0) -> Profile:
    rest = REST[sensor_id]
    return lambda t: rest + (offset if t >= start else 0.0)


def _both(bottom: Profile | None = None, side: Profile | None = None) -> dict[str, Profile]:
    return {
        SPECS[0].sensor_id: bottom or _still(SPECS[0].sensor_id),
        SPECS[1].sensor_id: side or _still(SPECS[1].sensor_id),
    }


def test_still_object_is_success() -> None:
    result = assess(_stream(_both()), EVENTS, SPECS)
    assert result.outcome is Outcome.SUCCESS
    assert result.decided_at == EVENTS.trial_end
    assert all(beam.verdict is BeamVerdict.WITHIN for beam in result.beams)


def test_small_displacement_within_tolerance_is_success() -> None:
    side = _still(SPECS[1].sensor_id, offset=0.003, start=2.0)
    assert assess(_stream(_both(side=side)), EVENTS, SPECS).outcome is Outcome.SUCCESS


def test_displacement_beyond_tolerance_is_failure() -> None:
    side = _still(SPECS[1].sensor_id, offset=0.008, start=2.2)
    result = assess(_stream(_both(side=side)), EVENTS, SPECS)
    assert result.outcome is Outcome.FAILURE
    assert result.decided_at == pytest.approx(2.2)
    assert result.reasons == (f'exceeded:{SPECS[1].sensor_id}',)


def test_displacement_in_the_guard_band_is_unknown() -> None:
    side = _still(SPECS[1].sensor_id, offset=0.0049, start=2.0)
    result = assess(_stream(_both(side=side)), EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert f'within_guard_band:{SPECS[1].sensor_id}' in result.reasons


def test_displacement_before_support_removal_is_not_assessed_but_persists() -> None:
    """A lift by the closing fingers is relative to the rest reference."""
    bottom = _still(SPECS[0].sensor_id, offset=0.021, start=1.0)
    assert assess(_stream(_both(bottom=bottom)), EVENTS, SPECS).outcome is Outcome.FAILURE


def test_falling_object_leaving_the_path_is_failure() -> None:
    def bottom(t: float) -> float | Validity:
        if t < 2.5:
            return REST[SPECS[0].sensor_id]
        fallen = REST[SPECS[0].sensor_id] - 0.5 * 9.81 * (t - 2.5) ** 2
        return fallen if fallen > 0.05 else Validity.OUT_OF_RANGE

    def side(t: float) -> float | Validity:
        return REST[SPECS[1].sensor_id] if t < 2.53 else Validity.NO_RETURN

    result = assess(_stream(_both(bottom=bottom, side=side)), EVENTS, SPECS)
    assert result.outcome is Outcome.FAILURE
    assert 2.5 < (result.decided_at or 0.0) < 2.6


def test_loss_seen_only_as_left_path_is_failure() -> None:
    side = _still(SPECS[1].sensor_id)
    result = assess(
        _stream(_both(side=lambda t: Validity.NO_RETURN if t > 2.1 else side(t))), EVENTS, SPECS
    )
    assert result.outcome is Outcome.FAILURE


def test_isolated_exceedance_is_unknown_not_failure() -> None:
    def side(t: float) -> float:
        return REST[SPECS[1].sensor_id] + (0.02 if abs(t - 2.5) < 0.005 else 0.0)

    result = assess(_stream(_both(side=side)), EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert f'isolated_exceedance:{SPECS[1].sensor_id}' in result.reasons


def test_isolated_left_path_is_unknown() -> None:
    def side(t: float) -> float | Validity:
        return Validity.NO_RETURN if abs(t - 2.5) < 0.005 else REST[SPECS[1].sensor_id]

    assert assess(_stream(_both(side=side)), EVENTS, SPECS).outcome is Outcome.UNKNOWN


def test_persistence_spans_invalid_samples() -> None:
    """A dropout between two clear exceedances neither breaks nor extends a run."""

    def side(t: float) -> float | Validity:
        if abs(t - 2.51) < 0.003:
            return Validity.DROPOUT
        return REST[SPECS[1].sensor_id] + (0.02 if 2.495 < t < 2.525 else 0.0)

    assert assess(_stream(_both(side=side)), EVENTS, SPECS).outcome is Outcome.FAILURE


def test_coverage_gap_is_unknown() -> None:
    side = _still(SPECS[1].sensor_id)
    result = assess(
        _stream(_both(side=lambda t: Validity.DROPOUT if 2.0 < t < 2.2 else side(t))),
        EVENTS,
        SPECS,
    )
    assert result.outcome is Outcome.UNKNOWN
    assert f'coverage_gap:{SPECS[1].sensor_id}' in result.reasons


def test_stream_ending_early_is_a_coverage_gap() -> None:
    result = assess(_stream(_both(), end=3.2), EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN


def test_scattered_dropouts_keep_coverage() -> None:
    side = _still(SPECS[1].sensor_id)

    def profile(t: float) -> float | Validity:
        return Validity.DROPOUT if round(t * RATE) % 7 == 0 else side(t)

    assert assess(_stream(_both(side=profile)), EVENTS, SPECS).outcome is Outcome.SUCCESS


def test_missing_beam_is_unknown() -> None:
    observations = [o for o in _stream(_both()) if o.sensor_id == SPECS[0].sensor_id]
    result = assess(observations, EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert f'missing:{SPECS[1].sensor_id}' in result.reasons


def test_missing_beam_does_not_hide_a_clear_failure() -> None:
    bottom = _still(SPECS[0].sensor_id, offset=-0.02, start=2.0)
    observations = [o for o in _stream(_both(bottom=bottom)) if o.sensor_id == SPECS[0].sensor_id]
    assert assess(observations, EVENTS, SPECS).outcome is Outcome.FAILURE


def test_unexpected_sensor_prevents_success() -> None:
    extra = [_observation('bench/franka_hand/laser_other', 1.0, 0, 0.1)]
    result = assess(_stream(_both()) + extra, EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert 'unexpected_sensor:bench/franka_hand/laser_other' in result.reasons


def test_calibration_mismatch_is_unknown() -> None:
    observations = [
        dataclasses.replace(o, calibration_version='bench-laser-calibration/0')
        if o.sensor_id == SPECS[0].sensor_id
        else o
        for o in _stream(_both())
    ]
    result = assess(observations, EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert f'calibration_mismatch:{SPECS[0].sensor_id}' in result.reasons


def test_uncalibrated_samples_only_reduce_coverage() -> None:
    side = _still(SPECS[1].sensor_id)
    observations = _stream(_both(side=lambda t: Validity.UNCALIBRATED if t > 1.6 else side(t)))
    assert assess(observations, EVENTS, SPECS).outcome is Outcome.UNKNOWN


@pytest.mark.parametrize(
    ('profile', 'reason'),
    [
        (lambda t: Validity.NO_RETURN if t < 1.0 else 0.085, 'reference_insufficient'),
        (lambda t: 0.085 + (0.002 if round(t * RATE) % 2 else 0.0), 'reference_unstable'),
        (lambda t: 0.148, 'reference_near_range_limit'),
    ],
)
def test_invalid_reference_is_unknown(profile: Profile, reason: str) -> None:
    result = assess(_stream(_both(side=profile)), EVENTS, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert f'{reason}:{SPECS[1].sensor_id}' in result.reasons


@pytest.mark.parametrize(
    'events',
    [
        dataclasses.replace(EVENTS, support_removed=0.1),
        dataclasses.replace(EVENTS, trial_end=math.nan),
        dataclasses.replace(EVENTS, reference_end=EVENTS.reference_start),
    ],
)
def test_inconsistent_events_are_unknown(events: TaskEvents) -> None:
    result = assess(_stream(_both()), events, SPECS)
    assert result.outcome is Outcome.UNKNOWN
    assert result.beams == ()


def test_no_sensors_is_unknown() -> None:
    assert assess(_stream(_both()), EVENTS, ()).outcome is Outcome.UNKNOWN


def test_order_of_observations_does_not_matter() -> None:
    side = _still(SPECS[1].sensor_id, offset=0.008, start=2.2)
    observations = _stream(_both(side=side))
    shuffled = list(observations)
    random.Random(1).shuffle(shuffled)
    assert (
        assess(shuffled, EVENTS, SPECS).to_record()
        == assess(observations, EVENTS, SPECS).to_record()
    )


def test_record_names_version_and_parameters() -> None:
    record = assess(_stream(_both()), EVENTS, SPECS).to_record()
    assert record['criterion'] == criterion.CRITERION_VERSION == 'bench-laser-retention/1'
    assert record['parameters_sha256'] == CriterionParameters().digest()
    assert len(str(record['parameters_sha256'])) == 64


def test_declared_parameters() -> None:
    """The parameters are the declared task and sensing requirements."""
    parameters = CriterionParameters()
    assert parameters.tolerance_m == 0.005  # 03B task tolerance
    assert parameters.max_gap_s == 0.1  # C01 coverage requirement
    assert parameters.guard == 3.0
    assert parameters.persistence == 2


@pytest.mark.parametrize(
    'changes',
    [{'tolerance_m': 0.0}, {'guard': -1.0}, {'persistence': 0}, {'reference_min_samples': 1}],
)
def test_invalid_parameters_are_refused(changes: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        CriterionParameters(**changes)  # type: ignore[arg-type]


def test_specs_from_records() -> None:
    records = [dataclasses.asdict(spec) for spec in SPECS]
    assert tuple(criterion.specs_from_records(records)) == SPECS


def test_criterion_reads_no_evaluator_or_simulator_module() -> None:
    text = Path(criterion.__file__).read_text(encoding='utf-8')
    for forbidden in (
        'grasping_simulation',
        'mujoco',
        '/evaluator',
        'retention_v2',
        'evaluator_retention',
        'ground_truth',
    ):
        assert forbidden not in text.split('"""', 2)[2]

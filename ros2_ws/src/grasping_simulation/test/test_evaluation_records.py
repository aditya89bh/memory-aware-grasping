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
"""Independent evaluation records, kept apart from application records."""

import json
from pathlib import Path

from grasping_simulation.evaluation import (
    classify_retention_v2,
    EvaluationRecord,
    EvaluationRecordV2,
    EvaluatorLabel,
    GRASP_DISPLACEMENT,
    GRASP_JOINT_EXCURSION,
    GRASP_PEAK_SPEED,
    join_by_trial,
    joint_excursion,
    label_retention,
    LOAD_APPLIED,
    LOAD_DISPLACEMENT,
    LOAD_WINDOW,
    NOT_IN_V1,
    OPTIONAL_MEASUREMENTS,
    peak_speed,
    PLACEMENT_ERROR,
    PLACEMENT_TILT,
    POST_LOAD_DISPLACEMENT,
    REMOVAL_DISPLACEMENT,
    REST_MOTION,
    RetentionClass,
    RetentionCriteria,
    RetentionCriteriaV2,
    v2_measurements_from_v1,
    write_evaluations,
)
import pytest

CRITERIA = RetentionCriteria()


def test_retention_labels() -> None:
    assert label_retention(0.0003, CRITERIA) is EvaluatorLabel.RETAINED
    assert label_retention(0.005, CRITERIA) is EvaluatorLabel.RETAINED
    assert label_retention(0.1175, CRITERIA) is EvaluatorLabel.NOT_RETAINED
    assert label_retention(None, CRITERIA) is EvaluatorLabel.UNKNOWN
    assert label_retention(float('nan'), CRITERIA) is EvaluatorLabel.UNKNOWN


def test_criteria_are_validated() -> None:
    with pytest.raises(ValueError, match='finite and positive'):
        RetentionCriteria(max_displacement_m=0.0)
    with pytest.raises(ValueError, match='finite and positive'):
        RetentionCriteria(window_s=float('inf'))


def _record(trial: str, label: EvaluatorLabel = EvaluatorLabel.RETAINED) -> EvaluationRecord:
    return EvaluationRecord(
        trial,
        'franka_hand',
        'trajectory',
        'cylinder_d50',
        label,
        CRITERIA,
        {'displacement_m': 0.0004},
    )


def test_records_are_written_separately(tmp_path: Path) -> None:
    path = tmp_path / 'evaluations.jsonl'
    write_evaluations([_record('t1'), _record('t2', EvaluatorLabel.NOT_RETAINED)], path)
    lines = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
    assert [entry['trial_id'] for entry in lines] == ['t1', 't2']
    assert lines[1]['label'] == 'not_retained' and lines[0]['source'] == 'evaluator'
    assert lines[0]['criteria']['max_displacement_m'] == 0.005


def test_records_are_joined_offline_by_trial_id() -> None:
    application: list[dict[str, object]] = [
        {'trial_id': 't1', 'outcome': {'label': 'unknown'}},
        {'trial_id': 't3'},
    ]
    pairs = join_by_trial(application, [_record('t1'), _record('t2')])
    assert pairs[0][1] is not None and pairs[0][1].label is EvaluatorLabel.RETAINED
    # The application's UNKNOWN stays UNKNOWN: the join does not relabel it.
    assert pairs[0][0]['outcome'] == {'label': 'unknown'}
    assert pairs[1][1] is None
    with pytest.raises(ValueError, match='appears twice'):
        join_by_trial(application, [_record('t1'), _record('t1')])
    repeated: list[dict[str, object]] = [{'trial_id': 't1'}, {'trial_id': 't1'}]
    with pytest.raises(ValueError, match='repeated trial id'):
        join_by_trial(repeated, [])
    with pytest.raises(ValueError, match='needs a trial id'):
        _record('')


# -- criterion v2 ------------------------------------------------------------

V2 = RetentionCriteriaV2()


def _phases(**changes: float | None) -> dict[str, float | None]:
    values: dict[str, float | None] = {
        PLACEMENT_ERROR: 0.0002,
        PLACEMENT_TILT: 0.1,
        REST_MOTION: 0.0001,
        GRASP_DISPLACEMENT: 0.0015,
        REMOVAL_DISPLACEMENT: 0.0001,
        LOAD_DISPLACEMENT: 0.0003,
        POST_LOAD_DISPLACEMENT: 0.0004,
        LOAD_APPLIED: 1.0,
        LOAD_WINDOW: 1.0,
        GRASP_PEAK_SPEED: 0.02,
        GRASP_JOINT_EXCURSION: 0.0,
    }
    values.update(changes)
    return values


@pytest.mark.parametrize(
    ('changes', 'expected'),
    [
        ({}, RetentionClass.RETAINED),
        ({PLACEMENT_ERROR: 0.0013}, RetentionClass.INVALID_PLACEMENT),
        ({PLACEMENT_TILT: 5.0}, RetentionClass.INVALID_PLACEMENT),
        ({REST_MOTION: 0.002}, RetentionClass.INVALID_PLACEMENT),
        ({GRASP_DISPLACEMENT: 0.186}, RetentionClass.LOST_DURING_GRASP),
        ({REMOVAL_DISPLACEMENT: 0.09}, RetentionClass.LOST_DURING_SUPPORT_REMOVAL),
        ({LOAD_DISPLACEMENT: 1.4}, RetentionClass.LOST_DURING_LOAD),
        ({POST_LOAD_DISPLACEMENT: 0.3}, RetentionClass.LOST_DURING_LOAD),
        ({GRASP_DISPLACEMENT: 0.0216}, RetentionClass.EXCESSIVE_DISPLACEMENT),
        ({LOAD_DISPLACEMENT: 0.0075}, RetentionClass.EXCESSIVE_DISPLACEMENT),
        ({LOAD_DISPLACEMENT: None}, RetentionClass.INVALID_EVALUATION),
        ({GRASP_DISPLACEMENT: float('nan')}, RetentionClass.INVALID_EVALUATION),
        ({LOAD_APPLIED: 0.0}, RetentionClass.INVALID_EVALUATION),
        ({LOAD_WINDOW: 0.5}, RetentionClass.INVALID_EVALUATION),
        # 03D: a non-physical ejection (simulation failure) is not a gripping failure.
        ({GRASP_PEAK_SPEED: 14.0, GRASP_DISPLACEMENT: 8.5}, RetentionClass.INVALID_EVALUATION),
        ({GRASP_PEAK_SPEED: float('inf')}, RetentionClass.INVALID_EVALUATION),
        # 03D: fingers crossed at -0.0099 m (range 0 to 0.04) at only 2 m/s.
        ({GRASP_JOINT_EXCURSION: 0.25, GRASP_PEAK_SPEED: 2.0}, RetentionClass.INVALID_EVALUATION),
        # 03C: fingers 0.63 mm past the limit after a capsule fell: physical.
        (
            {GRASP_JOINT_EXCURSION: 0.016, GRASP_DISPLACEMENT: 0.18},
            RetentionClass.LOST_DURING_GRASP,
        ),
        # A real drop from the grasp point stays below the speed limit.
        ({GRASP_PEAK_SPEED: 1.7, GRASP_DISPLACEMENT: 0.186}, RetentionClass.LOST_DURING_GRASP),
        # An unstable placement is not a gripping failure, even if lost later.
        ({PLACEMENT_ERROR: 0.004, GRASP_DISPLACEMENT: 0.2}, RetentionClass.INVALID_PLACEMENT),
    ],
)
def test_v2_classifications(changes: dict[str, float | None], expected: RetentionClass) -> None:
    assert classify_retention_v2(_phases(**changes), V2).classification is expected


def test_v2_never_retains_an_object_dropped_before_the_load() -> None:
    # 03C: on the floor, a dropped object does not move under a downward load.
    dropped = _phases(**{GRASP_DISPLACEMENT: 0.1865, LOAD_DISPLACEMENT: 0.00002})
    assert label_retention(0.00002, CRITERIA) is EvaluatorLabel.RETAINED  # v1, unchanged
    assert classify_retention_v2(dropped, V2).classification is RetentionClass.LOST_DURING_GRASP


def test_v2_retrospective_skips_only_unrecorded_checks() -> None:
    v1 = {
        'placement_error_m': 0.0027,
        'displacement_before_load_m': 0.1865,
        'drift_at_support_removal_m': 0.0,
        'displacement_under_load_m': 0.00002,
        'load_window_s': 1.0,
    }
    mapped = v2_measurements_from_v1(v1)
    assert classify_retention_v2(mapped, V2).classification is RetentionClass.INVALID_EVALUATION
    result = classify_retention_v2(mapped, V2, retrospective=True)
    assert result.classification is RetentionClass.INVALID_PLACEMENT
    assert set(result.skipped) == set(NOT_IN_V1) | set(OPTIONAL_MEASUREMENTS)


def test_v2_physical_validity_check_is_skipped_without_its_measurement() -> None:
    missing = {GRASP_PEAK_SPEED: None, GRASP_JOINT_EXCURSION: None}
    result = classify_retention_v2(_phases(**missing), V2)
    assert result.classification is RetentionClass.RETAINED
    assert result.skipped == (GRASP_PEAK_SPEED, GRASP_JOINT_EXCURSION)
    nonphysical = classify_retention_v2(_phases(**{GRASP_PEAK_SPEED: 9.0}), V2)
    assert nonphysical.reason.startswith('non-physical simulation')
    assert nonphysical.skipped == ()


def test_joint_excursion_is_a_fraction_of_the_range() -> None:
    assert joint_excursion(0.02, 0.0, 0.04) == 0.0
    assert joint_excursion(-0.01, 0.0, 0.04) == pytest.approx(0.25)
    assert joint_excursion(0.0605, 0.0, 0.04) == pytest.approx(0.5125)
    with pytest.raises(ValueError, match='empty joint range'):
        joint_excursion(0.0, 0.1, 0.1)


def test_peak_speed_from_consecutive_samples() -> None:
    samples = [(0.0, (0.0, 0.0, 0.0)), (0.01, (0.0, 0.001, 0.0)), (0.01, (5.0, 0.0, 0.0))]
    samples.append((0.02, (0.0, 0.2, 0.0)))  # an ejection: 0.199 m in 10 ms
    assert peak_speed(samples) == pytest.approx(19.9)
    assert peak_speed(samples[:1]) is None


def test_v2_criteria_are_validated() -> None:
    with pytest.raises(ValueError, match='finite and positive'):
        RetentionCriteriaV2(window_s=0.0)
    with pytest.raises(ValueError, match='below lost_displacement_m'):
        RetentionCriteriaV2(max_load_displacement_m=0.06)
    with pytest.raises(ValueError, match='at most 1'):
        RetentionCriteriaV2(min_window_fraction=1.5)


def test_v2_records_keep_their_rule_version(tmp_path: Path) -> None:
    result = classify_retention_v2(_phases(), V2)
    record = EvaluationRecordV2(
        't1',
        'franka_hand',
        'trajectory',
        'cylinder_d50',
        result.classification,
        result.reason,
        V2,
        _phases(),
    )
    path = tmp_path / 'evaluations_v2.jsonl'
    write_evaluations([record], path)
    entry = json.loads(path.read_text(encoding='utf-8'))
    assert entry['rule_version'] == 'evaluator-retention/2'
    assert entry['classification'] == 'retained' and 'label' not in entry

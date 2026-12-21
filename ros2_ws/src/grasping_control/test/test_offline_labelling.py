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

"""The offline labelling pipeline joins, verifies and labels, or rejects (05E C04)."""

import copy
import json
from pathlib import Path
from typing import Any

from experience_fixtures import adaptive_record, SIMULATION
from grasping_control.memory.ingestion import freeze_manifest_path
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
from offline_tools import labelling
import pytest

OBJECT = 'cyl_s040_h060_m0250_f050'
NOW = 2.0e9
# The expectation is a labelling.Expectation (a module loaded by path).
Expectation = Any
Run = tuple[Path, list[dict[str, Any]], Expectation]


def evaluation(record: dict[str, Any], classification: str = 'retained') -> dict[str, Any]:
    """Return an evaluator row (criterion v2) for ``record``, measurements included."""
    return {
        'backend': 'trajectory',
        'classification': classification,
        'criteria': {'load_n': 10.0},
        'gripper': record['gripper_id'],
        'measurements': {'grasp_displacement_m': 1e-6, 'contact_force_n': 12.0},
        'object_name': OBJECT,
        'reason': 'test',
        'rule_version': 'evaluator-retention/2',
        'skipped_checks': [],
        'source': 'evaluator:ros2',
        'trial_id': record['trial_id'],
    }


@pytest.fixture
def run(tmp_path: Path) -> Run:
    """Record three trials into a fresh database; return it, the records and the expectation."""
    records = [adaptive_record('franka_hand', repetition=r) for r in range(3)]
    database = tmp_path / 'experience.sqlite'
    with SqliteExperienceStore(database) as store:
        recorder = ExperienceRecorder(store, SIMULATION)
        for record in records:
            assert recorder.record(record).status == 'inserted'
    expected = labelling.Expectation(
        gripper='franka_hand',
        adaptive_config_sha256=str(records[0]['provenance']['config_sha256']),
        planned={str(r['trial_id']): OBJECT for r in records},
        provenance={'labelling_config_version': 'test'},
    )
    return database, records, expected


def _label(
    database: Path,
    records: list[dict[str, Any]],
    evaluations: list[dict[str, Any]],
    expected: Expectation,
) -> dict[str, dict[str, object]]:
    report = labelling.label_trials(database, records, evaluations, expected, lambda: NOW)
    return {str(row['trial_id']): row for row in report.rows}


def test_matched_trials_are_labelled_and_invalid_ones_counted_apart(run: Run) -> None:
    database, records, expected = run
    evaluations = [
        evaluation(records[0], 'retained'),
        evaluation(records[1], 'lost_during_load'),
        evaluation(records[2], 'invalid_evaluation'),
    ]
    rows = _label(database, records, evaluations, expected)
    statuses = [rows[str(r['trial_id'])]['status'] for r in records]
    assert statuses == ['labelled', 'labelled', 'invalid_evaluation']
    assert [rows[str(r['trial_id'])]['supervisory_outcome'] for r in records] == [
        'success',
        'failure',
        None,
    ]
    with SqliteExperienceStore(database) as store:
        labels = [stored.label for stored in store.supervisory_labels()]
        experiences = {e.experience_id: e for e in store.find(ExperienceFilter())}
    assert len(labels) == 3 and sum(label.usable for label in labels) == 2
    for label in labels:
        # The application's own outcome stays as it was; the label only copies it.
        assert experiences[label.experience_id].outcome.label.value == label.application_outcome
        text = json.dumps(label.to_dict())
        assert 'measurements' not in text and 'contact_force' not in text
        assert 'grasp_displacement' not in text and OBJECT not in text


def test_labelling_twice_stores_each_label_once(run: Run) -> None:
    database, records, expected = run
    evaluations = [evaluation(r) for r in records]
    first = _label(database, records, evaluations, expected)
    # A later run: another generation time, the same joined pairs.
    later = labelling.label_trials(database, records, evaluations, expected, lambda: NOW + 3600)
    rows = {str(row['trial_id']): row for row in later.rows}
    assert {row['store'] for row in rows.values()} == {'already_stored'}
    assert {k: r['label_id'] for k, r in rows.items()} == {
        k: r['label_id'] for k, r in first.items()
    }
    assert {row['status'] for row in rows.values()} == {'labelled'}
    with SqliteExperienceStore(database) as store:
        assert len(store.supervisory_labels()) == 3


def test_a_different_evaluation_of_a_labelled_trial_is_a_conflict(run: Run) -> None:
    database, records, expected = run
    _label(database, records, [evaluation(r) for r in records], expected)
    changed = [evaluation(records[0], 'lost_during_grasp')] + [evaluation(r) for r in records[1:]]
    rows = _label(database, records, changed, expected)
    target = rows[str(records[0]['trial_id'])]
    assert (target['status'], target['reason']) == ('rejected', 'conflicts with the stored label')
    with SqliteExperienceStore(database) as store:
        assert {s.label.reference_classification for s in store.supervisory_labels()} == {
            'retained'
        }


@pytest.mark.parametrize(
    ('change', 'reason'),
    [
        ('no_evaluation', 'missing evaluation'),
        ('no_record', 'missing application record'),
        ('duplicate_record', 'ambiguous: duplicate application records'),
        ('duplicate_evaluation', 'ambiguous: duplicate evaluations'),
        ('not_planned', 'trial not planned by the collection'),
        ('unfinished', 'incomplete application record (no start or finish)'),
        ('other_config', 'application record not from the frozen adaptive configuration'),
        ('criterion_v1', 'evaluation not under criterion v2'),
        ('other_source', 'evaluation not from the offline evaluator'),
        ('other_object', 'evaluation of another object than the planned one'),
        ('unknown_class', 'evaluation with an unknown classification'),
        ('edited_record', 'stored experience not converted from this record'),
        ('restarted', 'no stored experience for the trial'),
    ],
)
def test_unverifiable_pairs_are_rejected_with_their_reason(
    run: Run, change: str, reason: str
) -> None:
    database, records, expected = run
    records = copy.deepcopy(records)
    evaluations = [evaluation(r) for r in records]
    target = str(records[0]['trial_id'])
    if change == 'no_evaluation':
        evaluations.pop(0)
    elif change == 'no_record':
        records.pop(0)
    elif change == 'duplicate_record':
        records.append(copy.deepcopy(records[0]))
    elif change == 'duplicate_evaluation':
        evaluations.append(copy.deepcopy(evaluations[0]))
    elif change == 'not_planned':
        expected = labelling.Expectation(
            expected.gripper,
            expected.adaptive_config_sha256,
            {k: v for k, v in expected.planned.items() if k != target},
            expected.provenance,
        )
    elif change == 'unfinished':
        del records[0]['finished']
    elif change == 'other_config':
        records[0]['provenance']['config_sha256'] = '0' * 64
    elif change == 'criterion_v1':
        evaluations[0]['rule_version'] = 'evaluator-retention/1'
    elif change == 'other_source':
        evaluations[0]['source'] = 'operator:test_station'
    elif change == 'other_object':
        evaluations[0]['object_name'] = 'box_s030_h050_m0080_f100'
    elif change == 'unknown_class':
        evaluations[0]['classification'] = 'probably_fine'
    elif change == 'edited_record':
        records[0]['outcome']['label'] = 'success'
    elif change == 'restarted':
        records[0]['started']['wall'] += 1.0
    rows = _label(database, records, evaluations, expected)
    assert rows[target]['status'] == 'rejected'
    assert rows[target]['reason'] == reason
    assert 'label_id' not in rows[target]
    others = [row for key, row in rows.items() if key != target]
    assert others and all(row['status'] == 'labelled' for row in others)


def test_a_frozen_history_is_never_labelled(run: Run) -> None:
    database, records, expected = run
    freeze_manifest_path(database).write_text('{}')
    with pytest.raises(labelling.LabellingError, match='frozen'):
        _label(database, records, [evaluation(r) for r in records], expected)


def test_label_files_writes_one_audit_row_per_trial(run: Run, tmp_path: Path) -> None:
    database, records, expected = run
    application, evaluated = tmp_path / 'application.jsonl', tmp_path / 'evaluation_v2.jsonl'
    application.write_text(''.join(json.dumps(r) + '\n' for r in records))
    evaluated.write_text(''.join(json.dumps(evaluation(r)) + '\n' for r in records[:2]))
    audit = tmp_path / 'labelling.jsonl'
    report = labelling.label_files(database, application, evaluated, expected, audit, lambda: NOW)
    assert report.counts == {'labelled': 2, 'rejected': 1}
    assert report.rejections == {'missing evaluation': 1}
    assert len(audit.read_text().splitlines()) == 3

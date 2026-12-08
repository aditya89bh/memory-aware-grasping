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
    EvaluationRecord,
    EvaluatorLabel,
    join_by_trial,
    label_retention,
    RetentionCriteria,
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

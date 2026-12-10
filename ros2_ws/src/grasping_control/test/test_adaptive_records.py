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
"""Structured adaptive execution records (04B C18)."""

import json
from pathlib import Path

from grasping_control.application.adaptive import decisions_use_current_observations
from grasping_control.application.recording import TrialRecorder
import pytest
from test_adaptive_controller import _adaptive, HOLD, rig

GRIPPERS = pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])
# Words of evaluator records and simulator ground truth (grasping_simulation).
EVALUATOR_WORDS = ('displacement', 'odometry', 'evaluator', 'ground_truth', 'load_n', 'criterion')


@GRIPPERS
def test_the_record_holds_observations_decisions_adjustments_and_outcome(
    name: str, tmp_path: Path
) -> None:
    trial = _adaptive(name).run(object_category='medium')
    TrialRecorder(tmp_path / 'trials.jsonl', {'run': 'test'}).write(trial)
    line = json.loads((tmp_path / 'trials.jsonl').read_text().splitlines()[0])
    policy = line['policy']
    assert policy['schema'] == 'adaptive-execution-record/1' and policy['kind'] == 'adaptive'
    contact, hold, _ = HOLD[name]
    assert policy['initial_parameters']['effort'] == contact
    assert policy['final_parameters']['effort'] == hold
    assert policy['adjustment_count'] == len(policy['adjustments']) == 2
    assert {a['code'] for a in policy['adjustments']} == {'applied'}
    assert [d['kind'] for d in policy['decisions']] == [
        'potential_contact',
        'settled',
        'adjust',
        'adjustment_applied',
        'adjust',
        'adjustment_applied',
    ]
    assert all(d['reason'] for d in policy['decisions'])
    assert policy['termination'] == 'window_elapsed'
    assert policy['outcome_label'] == line['outcome']['label']
    assert policy['transitions'][0]['from'] == 'initialising'
    assert decisions_use_current_observations(policy) == []
    stamps = [o['stamp'] for o in policy['observations']]
    assert stamps == sorted(stamps) and len(set(stamps)) == len(stamps)


@GRIPPERS
def test_the_record_has_no_evaluator_data(name: str, tmp_path: Path) -> None:
    trial = _adaptive(name).run(object_category='medium')
    text = json.dumps(trial.policy_record())
    for word in EVALUATOR_WORDS:
        assert word not in text, word


def test_a_foreign_observation_is_detected() -> None:
    record = rig('franka_hand').run().policy_record()
    decisions = record['decisions']
    assert isinstance(decisions, list)
    decisions[0]['observation'] = {'stamp': -1.0}
    assert decisions_use_current_observations(record) == [
        'decision 0 (potential_contact) uses a foreign sample'
    ]

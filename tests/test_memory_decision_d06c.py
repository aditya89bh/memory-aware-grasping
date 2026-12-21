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

"""The D06C development analysis (06B step 3) on SYNTHETIC fixture files."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import shutil
import sys
from types import ModuleType

import pytest
from test_memory_experiment_analysis import _trial_id, PAIRS, run  # noqa: F401 (fixture)

REPOSITORY = Path(__file__).resolve().parents[1]
HERE = REPOSITORY / 'benchmarks' / 'memory_decision_authority'


def _module() -> ModuleType:
    sys.path.insert(0, str(HERE))
    spec = importlib.util.spec_from_file_location('d06c_analysis', HERE / 'development_06c.py')
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


d06c = _module()
ABSTAIN = '1 complete hold sweep(s) within the gates; 2 required'


def _rewrite(path: Path, change: object) -> None:
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    for row in rows:
        change(row)  # type: ignore[operator]
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows))


@pytest.fixture
def d06c_run(run: Path) -> Path:  # noqa: F811
    """
    Turn the four-arm fixture into a D06C run.

    Pairs 0-2 are complete (pair 3 lacks conventional). adaptive: final 30 N,
    retained (1, 0, 0); reduced hold: final 20 N, retained (1, 0, 0);
    memory: holds 20 / 30 / 40 N (recommended / abstained / recommended),
    retained (1, 0, 1).
    """
    shutil.copytree(run / 'adaptive', run / 'adaptive_reduced_hold')
    _rewrite(
        run / 'adaptive_reduced_hold' / 'obj_a' / 'application.jsonl',
        lambda r: r['policy'].update(final_effort=20.0, adjustment_count=0),
    )
    holds = {_trial_id(PAIRS[0]): 20.0, _trial_id(PAIRS[2]): 40.0, _trial_id(PAIRS[3]): 20.0}

    def memory(row: dict[str, object]) -> None:
        policy = row['policy']
        assert isinstance(policy, dict)
        hold = holds.get(str(row['trial_id']))
        policy['final_effort'] = hold or 30.0
        policy['memory_decision'] = {
            'source': 'memory' if hold else 'adaptive_frozen',
            'initial_decision_source': 'adaptive_frozen',
            'reasons': ['insufficient evidence: 0 supporting'],
            'hold': (
                {'status': 'recommended', 'changes_baseline': True, 'reasons': ['lowest']}
                if hold
                else {'status': 'abstained', 'reasons': [ABSTAIN]}
            ),
        }
        policy['effort_authority'] = {
            'initial_effort': {'source': 'baseline'},
            'hold_effort': {'source': 'memory' if hold else 'baseline'},
        }
        policy['adjustments'] = [{'code': 'applied'}, {'code': 'too_soon'}] if hold == 40.0 else []

    _rewrite(run / 'memory_aware' / 'obj_a' / 'application.jsonl', memory)
    experiment = json.loads((run / 'experiment.json').read_text())
    experiment['condition'] = 'D06C'
    (run / 'experiment.json').write_text(json.dumps(experiment))
    return run


def test_retention_and_applied_hold_per_arm(d06c_run: Path) -> None:
    report = d06c.analyse(d06c_run)
    assert report['complete_pairs'] == 3 and report['planned_pairs'] == 4
    memory = report['arms']['memory_aware']
    assert (memory['trials'], memory['retained']) == (3, 2)
    assert memory['applied_hold_effort']['mean'] == pytest.approx(30.0)
    assert memory['applied_hold_effort_retained']['mean'] == pytest.approx(30.0)
    assert memory['retention_wilson95'] is not None
    reduced = report['arms']['adaptive_reduced_hold']
    assert reduced['applied_hold_effort']['mean'] == 20.0 and reduced['retained'] == 1


def test_unnecessary_hold_is_measured_against_the_fixed_hold_references(d06c_run: Path) -> None:
    arms = d06c.analyse(d06c_run)['arms']
    # Pair 0: both references retained, h* = 20 N. Pair 2: neither did: no reference.
    assert arms['adaptive']['unnecessary_hold'] == {
        'retained_trials_with_reference': 1,
        'retained_trials_without_reference': 0,
        'mean': 10.0,
        'total': 10.0,
        'trials_above_reference': 1,
    }
    memory = arms['memory_aware']['unnecessary_hold']
    assert memory['mean'] == 0.0 and memory['retained_trials_without_reference'] == 1


def test_acceptance_counts_recommendations_and_abstentions_per_effort(d06c_run: Path) -> None:
    accepted = d06c.analyse(d06c_run)['memory_acceptance']
    assert accepted['hold_decision'] == {'abstained': 1, 'recommended (changes baseline)': 2}
    assert accepted['hold_abstention_reasons'] == {'1 complete hold sweep(s) within the gates': 1}
    assert accepted['initial_decision_source'] == {'adaptive_frozen': 3}
    assert accepted['executed_source']['hold_effort'] == {'baseline': 1, 'memory': 2}


def test_decision_changes_and_safety_regressions_are_paired(d06c_run: Path) -> None:
    report = d06c.analyse(d06c_run)
    against = report['memory_vs_adaptive']
    assert against['decision_changes'] == 2
    assert against['outcomes_where_changed'] == {
        'retained_both': 1,
        'memory_only': 1,
        'reference_only': 0,
        'neither': 0,
    }
    assert against['safety_regressions'] == {'reference_retained_memory_not': []}
    assert against['memory_retained_reference_not'] == [_trial_id(PAIRS[2])]
    assert report['arms']['memory_aware']['refused_or_unanswered_adjustments'] == 1
    assert report['reduced_hold_vs_adaptive']['decision_changes'] == 3


def test_a_regression_against_the_reduced_hold_is_listed(d06c_run: Path) -> None:
    _rewrite(
        d06c_run / 'adaptive_reduced_hold' / 'obj_a' / 'evaluation_v2.jsonl',
        lambda r: r.update(classification='retained'),
    )
    report = d06c.analyse(d06c_run)['memory_vs_reduced_hold']
    assert report['safety_regressions']['reference_retained_memory_not'] == [_trial_id(PAIRS[1])]


def test_only_a_d06c_run_is_analysed(run: Path) -> None:  # noqa: F811
    with pytest.raises(SystemExit, match='not a D06C run'):
        d06c.analyse(run)


def test_the_markdown_lists_every_arm(d06c_run: Path) -> None:
    text = d06c.markdown(d06c.analyse(d06c_run))
    for arm in d06c.ARMS:
        assert f'| {arm} |' in text


def test_the_post_hoc_breakdown_splits_by_hold_decision(d06c_run: Path) -> None:
    extra = d06c.analyse(d06c_run)['post_hoc']
    assert extra['by_hold_decision']['changed the baseline'] == {
        'trials': 2,
        'memory_retained': 2,
        'final_effort': {'20': 1, '40': 1},
        'adaptive_retained': 1,
        'adaptive_reduced_hold_retained': 1,
    }
    assert extra['by_hold_decision']['abstained']['trials'] == 1
    noise = extra['identical_effort_discordance']
    # Pair 1: memory abstained and ran 30 N, as adaptive did; both lost.
    assert noise['memory_aware vs adaptive'] == {'same_efforts': 1, 'outcome_differs': 0}
    # Pair 0: memory and the reduced hold both ran 20 N; both retained.
    assert noise['memory_aware vs adaptive_reduced_hold'] == {
        'same_efforts': 1,
        'outcome_differs': 0,
    }

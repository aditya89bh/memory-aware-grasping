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

"""The 06A comparative evaluation on SYNTHETIC fixture files."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType

import pytest

REPOSITORY = Path(__file__).resolve().parents[1]
POLICIES = ('conventional', 'adaptive', 'adaptive_matched_fixed', 'memory_aware')
LOADS = ('down_5n', 'down_10n', 'lateral_2n5', 'down_2n5')
PAIRS = [f'v2/franka_hand/obj_a/r1/{load}' for load in LOADS]


def _module() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_aware_experiment' / 'comparative.py'
    spec = importlib.util.spec_from_file_location('memory_comparative', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


comparative = _module()


def _id(pair: str) -> str:
    return 'v2-' + pair.split('/', 1)[1].replace('/', '-')


def _write(path: Path, rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows), encoding='utf-8')


# SYNTHETIC classifications per policy and pair.
OUTCOMES = {
    'conventional': ('retained', 'lost_during_load', 'invalid_evaluation', 'retained'),
    'adaptive': ('retained', 'lost_during_load', 'retained', 'retained'),
    'adaptive_matched_fixed': ('retained', 'retained', 'retained', 'retained'),
    'memory_aware': ('retained', 'retained', 'retained', 'lost_during_load'),
}
# Memory-aware: pair 0 memory at the baseline, 1 memory at 22 N (negative evidence),
# 2 memory at 18 N (incomplete history), 3 fallback.
MEMORY = (('memory', 20.0), ('memory', 22.0), ('memory', 18.0), ('adaptive_frozen', 20.0))


def _decision(trial: str, n: int) -> dict[str, object]:
    source, effort = MEMORY[n]
    entries = [
        {'experience_id': 'exp-s20', 'role': 'supporting', 'parameters': {'initial_effort': 20.0}}
    ]
    if n == 1:
        entries.append(
            {
                'experience_id': 'exp-down_10n-16',
                'role': 'negative',
                'parameters': {'initial_effort': 16.0},
            }
        )
    # An advisory finding that is the history's invalid evaluation, not a failure.
    findings: list[dict[str, object]] = (
        [{'experience_id': 'exp-lateral_2n5-18', 'verdict': 'advisory'}] if n == 2 else []
    )
    return {
        'trial_id': trial,
        'source': source,
        'baseline': {'category': 'small', 'parameters': {'initial_effort': 20.0}},
        'query': {'object_context': {'category': {'value': 'small'}}},
        'eligibility': {'entries': entries},
        'negative_evidence': {'findings': findings},
        'parameters': {'initial_effort': effort},
    }


def _application(policy: str, trial: str, n: int) -> dict[str, object]:
    effort = MEMORY[n][1] if policy == 'memory_aware' else 20.0
    record: dict[str, object] = {
        'kind': policy if policy == 'memory_aware' else 'adaptive',
        'initial_effort': effort,
        'final_effort': effort + 4.0,
        'adjustment_count': 1,
        'termination': 'window_elapsed',
        'final_state': 'completed',
        'initial_parameters': {'effort': effort, 'hold_effort': 30.0},
    }
    if policy == 'conventional':
        record = {'kind': 'conventional', 'termination': None, 'final_state': 'completed'}
    if policy == 'memory_aware':
        record['parameter_selection'] = {'source': MEMORY[n][0]}
        record['memory_decision'] = (
            {'source': 'memory'}
            if MEMORY[n][0] == 'memory'
            else {'source': 'adaptive_frozen', 'fallback': 'insufficient evidence: none'}
        )
    status = 'failed' if (policy, n) == ('conventional', 1) else 'succeeded'
    commands = [
        {
            'operation': 'grasp',
            'resolved': {'effort': {'value': 20.0}},
            'result': {'status': status},
        }
    ]
    duration = 4.0 if policy == 'memory_aware' else 3.0
    return {'trial_id': trial, 'duration_s': duration, 'policy': record, 'commands': commands}


@pytest.fixture
def run(tmp_path: Path) -> tuple[Path, Path]:
    base = tmp_path / 'E1' / 'franka_hand'
    ids = [_id(p) for p in PAIRS]
    for policy in POLICIES:
        directory = base / policy / 'obj_a'
        _write(
            directory / 'application.jsonl',
            [_application(policy, t, n) for n, t in enumerate(ids)],
        )
        _write(
            directory / 'evaluation_v2.jsonl',
            [
                {
                    'trial_id': t,
                    'gripper': 'franka_hand',
                    'classification': OUTCOMES[policy][n],
                    'measurements': {'load_displacement_m': 0.001},
                }
                for n, t in enumerate(ids)
            ],
        )
        _write(directory / 'load.jsonl', [{'trial_id': t, 'release_problem': ''} for t in ids])
        if policy == 'memory_aware':
            _write(
                directory / 'memory_decisions.jsonl', [_decision(t, n) for n, t in enumerate(ids)]
            )
    candidates = [
        {'effort': 16.0, 'share': 0.5},
        {'effort': 18.0, 'share': 0.5},
        {'effort': 20.0, 'share': 1.0},
        {'effort': 22.0, 'share': 1.0},
    ]
    experiment = {
        'condition': 'E1',
        'gripper': 'franka_hand',
        'history': {'sha256': 'f' * 64},
        'matched_choice': {
            'effort': 20.0,
            'baseline': 20.0,
            'unit': 'N',
            'candidates': candidates,
        },
        'groups': [{'object': 'obj_a', 'pairs': PAIRS}],
    }
    (base / 'experiment.json').write_text(json.dumps(experiment), encoding='utf-8')
    # SYNTHETIC labelled history: two tasks of obj_a over four efforts.
    rows: list[dict[str, object]] = []
    states = {
        'down_10n': {16: 'failure', 18: 'success', 20: 'success', 22: 'success'},
        'lateral_2n5': {16: 'success', 18: 'invalid', 20: 'rejected', 22: 'success'},
    }
    for load, grid in states.items():
        for effort, state in grid.items():
            row: dict[str, object] = {'trial_id': f'v2-franka_hand-obj_a-r0-{load}-e{effort}'}
            if state in ('success', 'failure'):
                row |= {
                    'status': 'labelled',
                    'supervisory_outcome': state,
                    'experience_id': f'exp-{load}-{effort}',
                }
            elif state == 'invalid':
                row |= {'status': 'invalid_evaluation', 'experience_id': f'exp-{load}-{effort}'}
            else:
                row |= {'status': 'rejected'}
            rows.append(row)
    labelling = tmp_path / 'labelling.jsonl'
    _write(labelling, rows)
    return base, labelling


def test_invalid_evaluations_are_kept_apart_from_physical_failures(run: tuple[Path, Path]) -> None:
    report = comparative.evaluate(*run)
    conventional = report['outcomes']['conventional']
    assert conventional['retained'] == 2 and conventional['invalid_evaluations'] == 1
    assert conventional['physical_non_retention'] == 1
    assert conventional['valid_evaluations'] == 3
    assert conventional['retention_rate_of_valid'] == pytest.approx(2 / 3)
    assert conventional['execution_failures'] == 1  # the failed grasp, counted separately


def test_paired_differences_cover_every_pair_of_policies(run: tuple[Path, Path]) -> None:
    paired = comparative.evaluate(*run)['paired']
    assert len(paired) == 6
    memory_adaptive = paired['adaptive_vs_memory_aware']
    assert (memory_adaptive['first_only'], memory_adaptive['second_only']) == (1, 1)
    assert memory_adaptive['retention_difference']['difference'] == pytest.approx(0.0)
    # The invalid pair is left out of the valid-pairs comparison.
    assert paired['conventional_vs_memory_aware']['valid_pairs']['pairs'] == 3
    assert paired['adaptive_vs_memory_aware']['duration_difference_s']['mean'] == pytest.approx(-1)


def test_memory_rates_effort_changes_and_their_origin(run: tuple[Path, Path]) -> None:
    memory = comparative.evaluate(*run)['memory']
    assert (memory['recommended'], memory['fallbacks']) == (3, 1)
    assert memory['fallback_reasons'] == {'insufficient evidence': 1}
    assert memory['initial_effort_changed'] == 2
    assert memory['initial_effort_delta'] == {'+0': 1, '+2': 1, '-2': 1}
    origins = {o['trial']: o for o in memory['origins']}
    assert origins[_id(PAIRS[1])]['origin'] == comparative.FAILURE_EVIDENCE
    incomplete = origins[_id(PAIRS[2])]
    assert incomplete['origin'] == comparative.INCOMPLETE
    assert incomplete['same_task_incomplete'] == {'18': 'invalid_evaluation', '20': 'not_stored'}
    assert [x['state'] for x in incomplete['non_supporting']] == ['invalid_evaluation']
    assert incomplete['failure_evidence'] == []
    assert origins[_id(PAIRS[1])]['failure_evidence'][0]['effort'] == 16.0


def test_improves_and_worsens_cases(run: tuple[Path, Path]) -> None:
    cases = comparative.evaluate(*run)['cases']['adaptive']
    assert [c['trial'] for c in cases['improves']] == [_id(PAIRS[1])]
    worsens = cases['worsens']
    assert [c['trial'] for c in worsens] == [_id(PAIRS[3])]
    assert worsens[0]['memory_source'].startswith('fallback')


def test_strata_by_category_and_object(run: tuple[Path, Path]) -> None:
    report = comparative.evaluate(*run)
    assert set(report['by_category']) == {'small'}
    assert report['by_object']['obj_a']['memory_aware']['retained'] == 3
    assert report['by_object']['obj_a']['conventional']['invalid'] == 1


def test_comparator_sensitivity_is_descriptive_and_reproduces_the_frozen_shares(
    run: tuple[Path, Path],
) -> None:
    sensitivity = comparative.evaluate(*run)['comparator_sensitivity']
    assert sensitivity['descriptive_only'] is True
    assert sensitivity['reproduces_frozen_shares'] is True
    assert sensitivity['frozen_choice'] == 20.0
    rules = list(sensitivity['rules'].values())
    assert rules[0]['choice'] == 20.0
    # Excluding the invalid 18 N trial raises 18 N to 1.0; the tie goes to the baseline.
    assert rules[1]['shares']['18'] == pytest.approx(1.0)
    assert rules[1]['choice'] == 20.0
    # Counting the trial that was not stored as a non-success moves the choice to 22 N.
    assert rules[2]['shares']['20'] == pytest.approx(0.5)
    assert rules[2]['choice'] == 22.0


def test_paired_difference_interval() -> None:
    assert comparative.paired_difference(0, 0, 0, 0)['ci95'] is None
    result = comparative.paired_difference(12, 9, 2, 21)
    low, high = result['ci95']
    assert result['difference'] == pytest.approx(7 / 44)
    assert low < result['difference'] < high and low >= -1 and high <= 1
    swapped = comparative.paired_difference(12, 2, 9, 21)
    assert swapped['ci95'][0] == pytest.approx(-high) and swapped['ci95'][1] == pytest.approx(-low)
    # No discordant pair: the interval still has width (small samples).
    low, high = comparative.paired_difference(5, 0, 0, 0)['ci95']
    assert low < 0 < high
    assert comparative.mean_difference([])['mean'] is None
    assert comparative.mean_difference([1.0, 1.0])['ci95'] == pytest.approx((1.0, 1.0))


def test_markdown_tables(run: tuple[Path, Path]) -> None:
    report = comparative.evaluate(*run)
    text = comparative.render(
        {
            'directory': 'E1',
            'grippers': {'franka_hand': report},
            'pooled_descriptive': comparative._pooled([report]),
        }
    )
    assert '| memory_aware | 3 | 75.0 % |' in text
    assert comparative.INCOMPLETE in text and 'Descriptive only' in text


def test_identical_configuration_separates_run_to_run_variation(run: tuple[Path, Path]) -> None:
    same = comparative.evaluate(*run)['identical_configuration']
    # Pairs 0 and 3 ran at the baseline 20 N in both arms; 1 and 2 did not.
    assert same['pairs'] == 2 and same['different_parameters']['pairs'] == 2
    table = same['adaptive_vs_memory_aware']
    assert (table['first_only'], table['second_only']) == (1, 0)
    assert same['different_parameters']['adaptive_vs_memory_aware']['second_only'] == 1

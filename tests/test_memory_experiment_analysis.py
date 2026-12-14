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

"""The memory-aware experiment analysis (05B C17) on SYNTHETIC fixture files."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType

import pytest

REPOSITORY = Path(__file__).resolve().parents[1]
POLICIES = ('conventional', 'adaptive', 'adaptive_matched_fixed', 'memory_aware')
PAIRS = [f'v2/franka_hand/obj_a/r1/load_{n}' for n in range(4)]


def _analysis() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_aware_experiment' / 'analyse.py'
    spec = importlib.util.spec_from_file_location('memory_experiment_analysis', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


analyse = _analysis()


def _trial_id(pair: str) -> str:
    return 'v2-' + pair.split('/', 1)[1].replace('/', '-')


def _write(path: Path, rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(r) + '\n' for r in rows), encoding='utf-8')


def _application(policy: str, trial_id: str, memory: bool) -> dict[str, object]:
    record: dict[str, object] = {
        'kind': 'memory_aware' if policy == 'memory_aware' else 'adaptive',
        'initial_effort': 22.0 if memory else 20.0,
        'final_effort': 30.0,
        'adjustment_count': 1,
        'termination': 'window_elapsed',
        'final_state': 'completed',
    }
    if policy == 'conventional':
        record = {'kind': 'conventional', 'termination': None, 'final_state': 'completed'}
    if policy == 'memory_aware':
        record['parameter_selection'] = {'source': 'memory' if memory else 'adaptive_frozen'}
        record['memory_decision'] = (
            {'source': 'memory'}
            if memory
            else {'source': 'adaptive_frozen', 'reasons': ['too_few_confirmed_successes: 2 < 3']}
        )
    commands = [
        {
            'operation': 'grasp',
            'resolved': {'effort': {'value': 20.0}},
            'result': {'status': 'succeeded'},
        }
    ]
    return {'trial_id': trial_id, 'duration_s': 3.0, 'policy': record, 'commands': commands}


# Retention per policy and pair (SYNTHETIC): memory-aware retains pair 2, adaptive does not.
RETAINED = {
    'conventional': (1, 0, 0, 1),
    'adaptive': (1, 0, 0, 1),
    'adaptive_matched_fixed': (1, 0, 1, 1),
    'memory_aware': (1, 0, 1, 1),
}


@pytest.fixture
def run(tmp_path: Path) -> Path:
    base = tmp_path / 'E1' / 'franka_hand'
    for policy in POLICIES:
        directory = base / policy / 'obj_a'
        pairs = PAIRS if policy != 'conventional' else PAIRS[:3]  # one incomplete pair
        ids = [_trial_id(p) for p in pairs]
        _write(
            directory / 'application.jsonl',
            [_application(policy, t, memory=(n >= 2)) for n, t in enumerate(ids)],
        )
        _write(
            directory / 'evaluation_v2.jsonl',
            [
                {
                    'trial_id': t,
                    'gripper': 'franka_hand',
                    'classification': 'retained' if RETAINED[policy][n] else 'lost_during_load',
                    'measurements': {'load_displacement_m': 0.001 * (n + 1)},
                }
                for n, t in enumerate(ids)
            ],
        )
        _write(directory / 'load.jsonl', [{'trial_id': t, 'release_problem': ''} for t in ids])
    experiment = {
        'condition': 'E1',
        'gripper': 'franka_hand',
        'pipeline_check': True,
        'history': {'sha256': 'f' * 64},
        'matched_choice': {'effort': 22.0},
        'groups': [{'object': 'obj_a', 'pairs': PAIRS}],
    }
    (base / 'experiment.json').write_text(json.dumps(experiment), encoding='utf-8')
    return base


def test_denominators_are_the_planned_pairs(run: Path) -> None:
    report = analyse.analyse(run)
    assert report['planned_pairs'] == 4 and report['complete_pairs'] == 3
    assert report['incomplete_pairs'] == {_trial_id(PAIRS[3]): ['conventional']}
    conventional = report['policies']['conventional']
    assert conventional['planned'] == 4 and conventional['trials'] == 3
    assert conventional['classifications_of_planned']['not_run'] == 1
    assert conventional['retention_rate_of_planned'] == pytest.approx(1 / 4)


def test_paired_discordants_use_complete_pairs_only(run: Path) -> None:
    paired = analyse.analyse(run)['paired']
    memory_adaptive = paired['memory_aware_vs_adaptive']
    assert memory_adaptive['pairs'] == 3
    assert (memory_adaptive['first_only'], memory_adaptive['second_only']) == (1, 0)
    assert paired['memory_aware_vs_adaptive_matched_fixed']['first_only'] == 0


def test_memory_activation_and_fallback_reasons(run: Path) -> None:
    memory = analyse.analyse(run)['policies']['memory_aware']['memory']
    assert memory['activated'] == 2 and memory['fallbacks'] == 2
    assert memory['fallback_reasons'] == {'too_few_confirmed_successes': 2}
    assert memory['recommended_initial_effort']['mean'] == 22.0


def test_conditional_results_are_descriptive_and_beside_all_trials(run: Path) -> None:
    report = analyse.analyse(run)
    conditional = report['conditional_on_activation']
    assert conditional['descriptive_only'] is True and conditional['pairs'] == 1
    assert 'paired' in report  # the all-trial results stay


def test_intervals_and_sign_test() -> None:
    assert analyse.wilson(0, 0) is None
    low, high = analyse.wilson(5, 10)
    assert low < 0.5 < high
    assert analyse.sign_test(0, 0) is None
    assert analyse.sign_test(3, 3) == pytest.approx(1.0)
    assert analyse.sign_test(5, 0) == pytest.approx(2 / 32)

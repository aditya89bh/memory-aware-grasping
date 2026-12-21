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

"""The D06B development analysis (06B C07) on SYNTHETIC fixture files."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType

import pytest
from test_memory_experiment_analysis import _trial_id, PAIRS, run  # noqa: F401 (fixture)

REPOSITORY = Path(__file__).resolve().parents[1]


def _development() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_decision_authority' / 'development.py'
    spec = importlib.util.spec_from_file_location('memory_decision_development', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


development = _development()


def _prepare(directory: Path, changed: str) -> None:
    """Give every adaptive-type trial a hold target of 30 N; memory sets 24 N / 40 N on one."""
    for arm in ('adaptive', 'adaptive_matched_fixed', 'memory_aware'):
        path = directory / arm / 'obj_a' / 'application.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        for row in rows:
            policy = row['policy']
            policy['initial_effort'] = 20.0
            policy['initial_parameters'] = {'effort': 20.0, 'hold_effort': 30.0}
            if arm == 'memory_aware':
                source = 'memory' if row['trial_id'] == changed else 'baseline'
                policy['effort_authority'] = {
                    'initial_effort': {'source': source},
                    'hold_effort': {'source': source},
                }
                if row['trial_id'] == changed:
                    policy['initial_effort'] = 24.0
                    policy['initial_parameters'] = {'effort': 24.0, 'hold_effort': 40.0}
                    policy['final_effort'] = 40.0
                    policy['adjustment_count'] = 2
                    policy['final_state'] = 'recovery_required'
        path.write_text(''.join(json.dumps(r) + '\n' for r in rows))


def test_effort_authority_per_arm(run: Path) -> None:  # noqa: F811
    _prepare(run, _trial_id(PAIRS[2]))
    report = development.analyse(run)
    memory = report['effort_authority']['memory_aware']
    assert memory['trials'] == 4
    assert memory['initial_effort']['distribution'] == {'20': 3, '24': 1}
    assert memory['target_hold_effort']['distribution'] == {'30': 3, '40': 1}
    assert memory['recovery_required'] == 1 and memory['adjustments'] == 5
    assert memory['effort_authority']['hold_effort'] == {'baseline': 3, 'memory': 1}
    conventional = report['effort_authority']['conventional']
    assert conventional['trials'] == 3 and conventional['escalated'] == 0
    assert conventional['target_hold_effort']['mean'] == 20.0
    adaptive = report['effort_authority']['adaptive']
    assert adaptive['escalated'] == 4 and adaptive['physical_failures'] == 2
    assert 'effort_authority' not in adaptive


def test_paired_differences_against_adaptive(run: Path) -> None:  # noqa: F811
    _prepare(run, _trial_id(PAIRS[2]))
    paired = development.analyse(run)['memory_vs_adaptive']
    assert paired['pairs'] == 3  # the incomplete pair is left out
    assert paired['initial_differs'] == 1 and paired['hold_differs'] == 1
    assert paired['final_differs'] == 1
    assert paired['mean_final_effort_difference'] == pytest.approx(10.0 / 3)
    assert paired['mean_adjustment_difference'] == pytest.approx(1 / 3)
    assert paired['memory_changed_an_effort'] == 1
    assert paired['retention_where_memory_changed_an_effort'] == {
        'memory_aware': 1,
        'adaptive': 0,
        'pairs': 1,
    }


def test_the_markdown_table_lists_every_arm(run: Path) -> None:  # noqa: F811
    text = development.markdown(development.analyse(run))
    for arm in ('conventional', 'adaptive', 'adaptive_matched_fixed', 'memory_aware'):
        assert f'| {arm} |' in text


def test_against_a_previous_memory_arm(run: Path, tmp_path: Path) -> None:  # noqa: F811
    import shutil

    previous = tmp_path / 'previous'
    shutil.copytree(run / 'memory_aware', previous)
    _prepare(run, _trial_id(PAIRS[2]))
    report = development.against_previous(previous, run / 'memory_aware')
    assert report['shared_trials'] == 4 and report['effort_differs'] == 4
    assert report['retained'] == {'previous': 3, 'revised': 3}

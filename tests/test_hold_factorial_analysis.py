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

"""The holding-effort factorial analysis (06B follow-up) on SYNTHETIC files."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType

REPOSITORY = Path(__file__).resolve().parents[1]


def _module() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_decision_authority' / 'hold_factorial.py'
    spec = importlib.util.spec_from_file_location('hold_factorial', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


factorial = _module()


def _write(directory: Path, rows: list[tuple[str, float, float, float, str]]) -> None:
    """Rows: (trial id, initial, target hold, final, classification)."""
    directory.mkdir(parents=True, exist_ok=True)
    applications, evaluations = [], []
    for trial, initial, hold, final, classification in rows:
        applications.append(
            {
                'trial_id': trial,
                'duration_s': 3.0,
                'policy': {
                    'initial_parameters': {'effort': initial, 'hold_effort': hold},
                    'final_effort': final,
                    'adjustment_count': int(final != initial),
                    'adjustments': [],
                    'final_state': 'completed',
                    'termination': 'window_elapsed',
                },
            }
        )
        evaluations.append({'trial_id': trial, 'classification': classification})
    for name, lines in (('application.jsonl', applications), ('evaluation_v2.jsonl', evaluations)):
        (directory / name).write_text(''.join(json.dumps(r) + '\n' for r in lines))


def test_sweeps_combine_the_history_baseline_and_flag_truncation(tmp_path: Path) -> None:
    a, b, c = (f'v2-franka_hand-obj_{n}-r0-down_10n' for n in 'abc')
    _write(
        tmp_path / 'factorial' / 'franka_hand',
        [
            (f'{a}-e20-h20', 20.0, 20.0, 20.0, 'lost_during_load'),
            (f'{a}-e20-h40', 20.0, 40.0, 40.0, 'retained'),
            (f'{b}-e20-h20', 20.0, 20.0, 20.0, 'retained'),
            (f'{b}-e20-h40', 20.0, 40.0, 30.0, 'retained'),  # stopped early
            (f'{c}-e20-h20', 20.0, 20.0, 20.0, 'retained'),
            (f'{c}-e20-h40', 20.0, 40.0, 40.0, 'retained'),
            (f'{a}-e16-h40', 16.0, 40.0, 40.0, 'retained'),
        ],
    )
    _write(
        tmp_path / 'history' / 'franka_hand',
        [
            (f'{a}-e20', 20.0, 30.0, 30.0, 'retained'),
            (f'{b}-e20', 20.0, 30.0, 30.0, 'retained'),
            (f'{c}-e20', 20.0, 30.0, 30.0, 'invalid_evaluation'),
            (f'{a}-e24', 24.0, 30.0, 30.0, 'retained'),  # not a baseline trial
        ],
    )
    report = factorial.analyse(tmp_path / 'factorial', tmp_path / 'history')
    franka = report['grippers']['franka_hand']
    assert 'robotiq_2f85' not in report['grippers']
    sweeps = franka['stage_a_sweeps']
    assert sweeps['baseline_trials_from_history'] == 3 and sweeps['complete'] == 1
    assert sweeps['retention_patterns_low_base_high'] == {'xRR': 1}
    assert sweeps['hold_choice_changes_retention'] == 1
    assert sweeps['lowest_retaining_hold'] == {'30': 1}
    assert sorted(sweeps['incomplete']) == [b, c]
    assert sweeps['incomplete'][b] == ['40: target not reached']
    assert franka['cells']['A e20 h40']['truncated'] == 1
    assert franka['cells']['B e16 h40']['trials'] == 1
    assert franka['cells']['A e20 h20']['physical_failures'] == 1


def test_a_recollection_replaces_trials_and_is_compared_per_cell(tmp_path: Path) -> None:
    a, b = (f'v2-franka_hand-obj_{n}-r0-down_10n' for n in 'ab')
    _write(
        tmp_path / 'factorial' / 'franka_hand',
        [
            (f'{a}-e20-h20', 20.0, 20.0, 20.0, 'lost_during_load'),
            (f'{a}-e20-h40', 20.0, 40.0, 30.0, 'retained'),  # cut short
            (f'{b}-e20-h20', 20.0, 20.0, 20.0, 'retained'),
            (f'{b}-e20-h40', 20.0, 40.0, 40.0, 'retained'),
        ],
    )
    _write(
        tmp_path / 'again' / 'franka_hand',
        [
            (f'{a}-e20-h40', 20.0, 40.0, 40.0, 'retained'),
            (f'{b}-e20-h40', 20.0, 40.0, 40.0, 'lost_during_load'),
        ],
    )
    _write(
        tmp_path / 'history' / 'franka_hand',
        [(f'{a}-e20', 20.0, 30.0, 30.0, 'retained'), (f'{b}-e20', 20.0, 30.0, 30.0, 'retained')],
    )
    report = factorial.analyse(tmp_path / 'factorial', tmp_path / 'history', tmp_path / 'again')
    assert report['analysis'] == 'hold-factorial-analysis/2'
    franka = report['grippers']['franka_hand']
    assert franka['trials'] == 4  # replaced, not added
    assert franka['cells']['A e20 h40']['truncated'] == 0
    assert franka['stage_a_sweeps']['complete'] == 2
    assert franka['stage_a_sweeps']['retention_patterns_low_base_high'] == {'RRx': 1, 'xRR': 1}
    again = franka['recollection']
    assert (again['trials'], again['replaced'], again['not_in_factorial']) == (2, 2, [])
    cell = again['cells']['A e20 h40']
    assert (cell['factorial']['truncated'], cell['recollection']['truncated']) == (1, 0)
    assert cell['classification_changes'] == {'retained -> lost_during_load': 1}
    assert cell['unchanged'] == 1
    assert (
        'recollection'
        not in factorial.analyse(tmp_path / 'factorial', tmp_path / 'history')['grippers'][
            'franka_hand'
        ]
    )

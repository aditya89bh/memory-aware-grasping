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
The memory-aware decision demo (05A C22).

Runs scripts/demo_memory_aware_grasping.py: the real recorded history
(unknown outcomes only) must fall back, the labelled synthetic history
must activate, on both grippers, and the committed results must be what
the demo produces.
"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType

REPOSITORY = Path(__file__).resolve().parents[4]


def _demo() -> ModuleType:
    path = REPOSITORY / 'scripts' / 'demo_memory_aware_grasping.py'
    spec = importlib.util.spec_from_file_location('demo_memory_aware_grasping', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_the_demo_falls_back_on_the_recorded_history_and_activates_on_fixtures(
    tmp_path: Path,
) -> None:
    demo = _demo()
    rows = demo.run(tmp_path)
    assert [(r['gripper'], r['source']) for r in rows] == [
        ('franka_hand', 'adaptive_frozen'),
        ('franka_hand', 'memory'),
        ('robotiq_2f85', 'adaptive_frozen'),
        ('robotiq_2f85', 'memory'),
    ]
    recorded = [r for r in rows if r['history'].startswith('recorded')]
    assert all(r['confirmed_successes_supporting'] == 0 for r in recorded)
    assert all(r['initial_effort'] == r['baseline_initial_effort'] for r in recorded)
    synthetic = [r for r in rows if r['history'].startswith('SYNTHETIC')]
    assert all(r['confirmed_successes_supporting'] == 3 for r in synthetic)
    assert 'not evidence' in demo.table(rows)
    summary = json.loads((tmp_path / 'summary.json').read_text(encoding='utf-8'))
    assert 'not evidence' in summary['note']


def test_the_recorded_history_is_never_transferred_across_grippers(tmp_path: Path) -> None:
    _demo().run(tmp_path)
    for line in (tmp_path / 'decisions.jsonl').read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        gripper = record['query']['hardware']['gripper_id']
        for retrieved in record['retrieval']['retrieved']:
            assert retrieved['compatibility']['compatible']
        if record['history'] == 'recorded':
            stages = [r['stage'] for r in record['retrieval']['rejected']]
            # The other gripper's 8 trials, and this gripper's 3 beyond the top 5.
            assert sorted(stages) == ['compatibility'] * 8 + ['ranking'] * 3
            for rejected in record['retrieval']['rejected']:
                if rejected['stage'] == 'compatibility':
                    assert (
                        f"is not '{gripper}' (no cross-gripper transfer)" in rejected['reasons'][0]
                    )
            assert all(r['evidence']['class'] == 'none' for r in record['retrieval']['retrieved'])
        else:
            synthetic = record['selection']['candidates']
            assert synthetic and all(c['experience_id'].startswith('exp-0000') for c in synthetic)


def test_the_committed_results_are_reproduced(tmp_path: Path) -> None:
    _demo().run(tmp_path)
    committed = REPOSITORY / 'results' / 'memory_aware_demo'
    for name in ('summary.json', 'decisions.jsonl'):
        assert (tmp_path / name).read_text(encoding='utf-8') == (committed / name).read_text(
            encoding='utf-8'
        ), name

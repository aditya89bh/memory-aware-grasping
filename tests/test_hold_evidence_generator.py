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

"""The holding-effort evidence index generator (06B step 3): statuses and opaque ids."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import ModuleType
from typing import Any

REPOSITORY = Path(__file__).resolve().parents[1]


def _module() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_decision_authority' / 'hold_evidence.py'
    spec = importlib.util.spec_from_file_location('hold_evidence_generator', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


generator = _module()


def _trial(
    status: str = 'labelled',
    outcome: str | None = 'success',
    target: float = 30.0,
    final: float | None = 30.0,
    attempted: bool = True,
) -> dict[str, Any]:
    label = {'status': status, 'experience_id': 'exp-1', 'supervisory_outcome': outcome}
    return {'attempted': attempted, 'label': label, 'execution': (target, final)}


def test_a_level_is_valid_only_when_labelled_and_executed_at_its_target() -> None:
    assert generator.status_of(_trial()) == ('success', 'exp-1')
    assert generator.status_of(_trial(outcome='failure')) == ('failure', 'exp-1')
    assert generator.status_of(_trial(final=26.0)) == ('not_at_target', 'exp-1')
    assert generator.status_of(_trial(final=None)) == ('not_at_target', 'exp-1')
    assert generator.status_of(_trial(status='invalid_evaluation', outcome=None)) == (
        'invalid_evaluation',
        'exp-1',
    )
    rejected = {'attempted': True, 'label': {'status': 'rejected'}, 'execution': None}
    assert generator.status_of(rejected) == ('not_stored', None)
    assert generator.status_of(None) == ('not_attempted', None)
    assert generator.status_of(_trial(attempted=False)) == ('not_attempted', None)


def test_sweep_ids_are_opaque_and_distinguish_the_initial_effort() -> None:
    context = 'v2-franka_hand-box_s030_h050_m0300_f050-r0-down_10n'
    first = generator.sweep_id('franka_hand', context, 20.0)
    assert first.startswith('hold-sweep-') and 'box' not in first
    assert first == generator.sweep_id('franka_hand', context, 20.0)
    assert first != generator.sweep_id('franka_hand', context, 16.0)
    assert first != generator.sweep_id('robotiq_2f85', context, 20.0)

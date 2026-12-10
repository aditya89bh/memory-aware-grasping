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
"""The adaptive grasping demo's summary (no ROS: synthetic results)."""

import importlib.util
from pathlib import Path
import sys
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[1]


def _demo() -> ModuleType:
    path = REPO_ROOT / 'scripts' / 'demo_adaptive_grasping.py'
    spec = importlib.util.spec_from_file_location('demo_adaptive_grasping', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_the_demo_runs_development_scenarios_of_both_grippers_only() -> None:
    demo = _demo()
    assert demo.GRIPPERS == ('franka_hand', 'robotiq_2f85')
    assert demo.POLICIES == ('conventional', 'adaptive')


def test_the_summary_pairs_policies_and_separates_application_from_evaluator() -> None:
    demo = _demo()
    row = {
        'termination': 'window_elapsed',
        'final_effort': 30.0,
        'adjustments': 1,
        'application': 'unknown',
        'evaluator': 'retained',
    }
    text = demo.summary({'adaptive': {'t1': row}, 'conventional': {}})
    assert 't1 | adaptive | window_elapsed | 30.0 | 1 | unknown | retained' in text
    assert 't1 | conventional | not run' in text
    assert 'never reaches the application' in text
    assert 'success' not in text

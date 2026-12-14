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

"""The collection configuration matches the 05C approval; it may not run without a source."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys

REPOSITORY = Path(__file__).resolve().parents[1]
_SPEC = importlib.util.spec_from_file_location(
    'test_verify_collection_config',
    REPOSITORY / 'benchmarks' / 'experience_collection' / 'verify_config.py',
)
assert _SPEC is not None and _SPEC.loader is not None
verify_config = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = verify_config
_SPEC.loader.exec_module(verify_config)


def test_the_collection_matches_the_approval() -> None:
    record = verify_config.verify()
    assert record['problems'] == []
    assert record['planned_trials'] == 600
    assert record['planned_per_gripper'] == {'franka_hand': 300, 'robotiq_2f85': 300}
    assert record['memory_selection']['version'] == '1.0.0'


def test_the_collection_may_not_run_without_an_authorised_source(tmp_path: Path) -> None:
    refused = tmp_path / 'refused.json'
    refused.write_text(json.dumps({'passed': False}), encoding='utf-8')
    record = verify_config.verify(refused)
    assert record['confirmation_source_authorised'] is False
    assert record['collection_may_run'] is False
    missing = verify_config.verify(tmp_path / 'absent.json')
    assert missing['confirmation_source_authorised'] is None
    assert missing['collection_may_run'] is False


def test_an_authorised_source_alone_does_not_approve_the_collection(tmp_path: Path) -> None:
    passed = tmp_path / 'passed.json'
    passed.write_text(json.dumps({'passed': True}), encoding='utf-8')
    record = verify_config.verify(passed)
    assert record['collection']['status'] == 'declared'
    assert record['collection_may_run'] is False  # the owner's approval is separate

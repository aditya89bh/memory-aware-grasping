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
"""Holding-effort evidence quality and evidence-quality/2 (06B step 3)."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from grasping_control.memory.evidence_quality import (
    EvidenceQualityError,
    load_evidence_quality,
    RULE_2,
)
from grasping_control.memory.hold_evidence import (
    HoldEvidenceError,
    load_hold_evidence,
    RULE,
    SCHEMA,
)
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
SHIPPED_HOLD = CONFIG / 'memory_hold_evidence_sim_supervised_v1.json'
SHIPPED_QUALITY_2 = CONFIG / 'memory_evidence_quality_sim_supervised_v2.json'


def _index(tmp_path: Path, sweeps: dict[str, dict[str, str]]) -> Path:
    data = {
        'schema': SCHEMA,
        'rule': RULE,
        'levels': {'franka_hand': [20.0, 30.0, 40.0]},
        'sources': {'franka_hand': {'baseline': {'collection': 'h', 'sha256': 'a' * 64}}},
        'sweeps': {
            sid: {'gripper': 'franka_hand', 'initial_effort': 20.0, 'levels': levels}
            for sid, levels in sweeps.items()
        },
        'experiences': {
            f'exp-{sid}-{level}': [sid, level, status]
            for sid, levels in sweeps.items()
            for level, status in levels.items()
            if status not in ('not_stored', 'not_attempted')
        },
    }
    path = tmp_path / 'hold.json'
    path.write_text(json.dumps(data))
    return path


def test_only_valid_levels_of_complete_sweeps_are_hold_evidence(tmp_path: Path) -> None:
    path = _index(
        tmp_path,
        {
            'a': {'20': 'failure', '30': 'success', '40': 'success'},
            'b': {'20': 'success', '30': 'not_at_target', '40': 'success'},
        },
    )
    index = load_hold_evidence(path, hashlib.sha256(path.read_bytes()).hexdigest())
    complete, partial = index.evidence('exp-a-20'), index.evidence('exp-b-20')
    assert complete is not None and complete.qualified and complete.status == 'failure'
    assert complete.level == 20.0 and complete.sweep.initial_effort == 20.0
    assert partial is not None and not partial.qualified  # its sweep is incomplete
    shortfall = index.evidence('exp-b-30')
    assert shortfall is not None and not shortfall.qualified
    assert index.evidence('exp-unknown') is None
    assert index.names('franka_hand', 'a' * 64) and not index.names('franka_hand', 'b' * 64)
    assert not index.names('robotiq_2f85', 'a' * 64)


def test_a_changed_or_inconsistent_index_is_refused(tmp_path: Path) -> None:
    path = _index(tmp_path, {'a': {'20': 'success', '30': 'success', '40': 'success'}})
    with pytest.raises(HoldEvidenceError, match='not the pinned'):
        load_hold_evidence(path, '0' * 64)
    data = json.loads(path.read_text())
    data['sweeps']['a']['levels'] = {'20': 'success', '30': 'success'}  # a level missing
    path.write_text(json.dumps(data))
    with pytest.raises(HoldEvidenceError, match='every level'):
        load_hold_evidence(path)
    data = json.loads(SHIPPED_HOLD.read_text())
    experience = next(iter(data['experiences']))
    data['experiences'][experience][2] = (
        'success' if (data['experiences'][experience][2] != 'success') else 'failure'
    )
    path.write_text(json.dumps(data))
    with pytest.raises(HoldEvidenceError, match='inconsistent'):
        load_hold_evidence(path)


def test_the_shipped_hold_index_covers_both_grippers() -> None:
    index = load_hold_evidence(SHIPPED_HOLD)
    assert index.levels == {'franka_hand': (20.0, 30.0, 40.0), 'robotiq_2f85': (2.5, 3.5, 4.5)}
    for gripper in index.levels:
        sweeps = [s for s in index.sweeps.values() if s.gripper == gripper]
        assert len(sweeps) == 90  # 60 at the baseline initial effort, 2 x 15 on down_10n
        # baseline, low and high; the superseded trials are in the low (factorial) history
        assert len(index.sources[gripper]) == 3
    assert sum(s.complete for s in index.sweeps.values()) == 76 + 73


def test_evidence_quality_2_adds_not_at_target_and_rule_1_refuses_it(tmp_path: Path) -> None:
    index = load_evidence_quality(SHIPPED_QUALITY_2)
    assert index.rule == RULE_2
    statuses = {s for sweep in index.sweeps.values() for s in sweep.statuses.values()}
    assert 'not_at_target' in statuses
    assert sum(sweep.complete for sweep in index.sweeps.values()) == 7 + 13
    short = next(e for e, (_, status) in index.experiences.items() if status == 'not_at_target')
    assert not index.qualify(short).qualified
    data = json.loads(SHIPPED_QUALITY_2.read_text())
    data['rule'] = 'evidence-quality/1'
    path = tmp_path / 'q.json'
    path.write_text(json.dumps(data))
    with pytest.raises(EvidenceQualityError, match='unknown statuses'):
        load_evidence_quality(path)

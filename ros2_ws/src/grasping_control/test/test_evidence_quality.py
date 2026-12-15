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
The evidence-quality rule and memory-eligibility/3+evidence-quality (06B C02).

Decisions run against a real SQLite store and the as-of history with
fixture labels (memory_fixtures.supervisory); the evidence-quality index
is a fixture written per test, except where the shipped index is checked.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
import hashlib
import json
from pathlib import Path

from grasping_control.memory.eligibility_policy import (
    EligibilityPolicy,
    EligibilityPolicyError,
    EVIDENCE_QUALITY_VERSION,
    load_eligibility_policy,
)
from grasping_control.memory.evidence_quality import (
    EvidenceQualityError,
    load_evidence_quality,
    RULE,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by
from grasping_control.memory.recommendation import BASELINE, MEMORY, recommend, Recommendation
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import baseline, query, SELECTION, supervisory, trial
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
SHIPPED = CONFIG / 'memory_eligibility_evidence_quality.yaml'
EFFORTS = ('16', '18', '20', '22', '24')
# Planned statuses of one sweep: (experience or None, status)
Planned = Sequence[tuple[Experience | None, str]]
CLASSIFICATION = {
    'success': 'retained',
    'failure': 'lost_during_load',
    'invalid_evaluation': 'invalid_evaluation',
}


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


def _index(path: Path, sweeps: Sequence[Planned]) -> str:
    data: dict[str, object] = {
        'schema': 'memory-evidence-quality/1',
        'rule': RULE,
        'sources': {},
        'sweeps': {},
        'experiences': {},
    }
    for n, sweep in enumerate(sweeps):
        sid = f'sweep-{n:020x}'
        data['sweeps'][sid] = {  # type: ignore[index]
            'gripper': 'franka_hand',
            'statuses': {EFFORTS[i]: status for i, (_, status) in enumerate(sweep)},
        }
        for experience, status in sweep:
            if experience is not None:
                data['experiences'][experience.experience_id] = {  # type: ignore[index]
                    'sweep': sid,
                    'status': status,
                }
    raw = json.dumps(data, sort_keys=True).encode()
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


def _policy(tmp_path: Path, sweeps: Sequence[Planned], **changes: object) -> Path:
    digest = _index(tmp_path / 'index.json', sweeps)
    policy: dict[str, object] = {
        'schema': 'memory-eligibility-policy/2',
        'version': EVIDENCE_QUALITY_VERSION,
        'status': 'development',
        'selections': [{'version': SELECTION.version, 'sha256': SELECTION.sha256}],
        'evidence': {
            'confirmed': True,
            'simulation_supervised': {
                'label_schema': 'offline-supervisory-label/1',
                'label_source': 'offline-mujoco-evaluator',
                'criterion_versions': ['evaluator-retention/2'],
            },
            'quality': {'rule': RULE, 'index': 'index.json', 'sha256': digest},
        },
    }
    policy.update(changes)
    path = tmp_path / 'policy.yaml'
    path.write_text(yaml.safe_dump(policy), encoding='utf-8')
    return path


def _recommend(
    tmp_path: Path, sweeps: Sequence[Planned], policy: EligibilityPolicy | None = None
) -> Recommendation:
    policy = policy or load_eligibility_policy(_policy(tmp_path, sweeps))
    clock = Clock(0.0)
    store = SqliteExperienceStore(tmp_path / 'memory.db', clock=clock)
    for sweep in sweeps:
        for experience, status in sweep:
            if experience is None:
                continue
            clock.now = finished_by(experience) + 5.0
            store.insert(experience)
            clock.now += 60.0
            store.submit_supervisory_label(
                supervisory(experience, CLASSIFICATION[status], finished_by(experience) + 30.0)
            )
    return recommend(store, query(), baseline(), SELECTION, policy=policy)


def _sweep(first: int, statuses: Sequence[str], efforts: Sequence[float]) -> Planned:
    return [
        (None if status in ('not_stored', 'not_attempted') else trial(first + i, effort=e), status)
        for i, (status, e) in enumerate(zip(statuses, efforts, strict=False))
    ]


EFFORT_VALUES = (16.0, 18.0, 20.0, 22.0, 24.0)


def test_the_shipped_policy_pins_selection_1_0_0_and_the_index() -> None:
    policy = load_eligibility_policy(SHIPPED)
    assert policy.version == EVIDENCE_QUALITY_VERSION and policy.status == 'development'
    assert (SELECTION.version, SELECTION.sha256) in policy.selections
    assert policy.quality is not None and policy.quality.rule == RULE
    identity = policy.identity()
    assert identity['evidence_quality_sha256'] == policy.quality.sha256
    policy.check(SELECTION)


def test_the_shipped_index_excludes_the_incomplete_franka_sweeps() -> None:
    policy = load_eligibility_policy(SHIPPED)
    assert policy.quality is not None
    index = policy.quality
    franka = [s for s in index.sweeps.values() if s.gripper == 'franka_hand']
    robotiq = [s for s in index.sweeps.values() if s.gripper == 'robotiq_2f85']
    assert (len(franka), sum(not s.complete for s in franka)) == (60, 5)
    assert (len(robotiq), sum(not s.complete for s in robotiq)) == (60, 4)
    excluded = [
        e
        for e, (sid, status) in index.experiences.items()
        if status == 'success' and not index.sweeps[sid].complete
    ]
    assert len(excluded) == 17
    assert all(index.sweeps[index.experiences[e][0]].gripper == 'franka_hand' for e in excluded)
    # Nothing is fabricated: only stored experiences are indexed.
    assert len(index.experiences) == 295 + 300


def test_the_index_names_no_scenario() -> None:
    raw = (CONFIG / 'memory_evidence_quality_sim_supervised_v1.json').read_text()
    for token in ('cyl_', 'box_', 'sph_', 'tall_', 'diag_', 'down_', 'lateral_', 'v2-', '/r0'):
        assert token not in raw


def test_a_complete_sweep_supports_memory(tmp_path: Path) -> None:
    sweep = _sweep(1, ['success'] * 5, EFFORT_VALUES)
    result = _recommend(tmp_path, [sweep])
    assert result.source == MEMORY
    assert result.eligibility is not None
    assert len(result.eligibility.supporting) == 5
    assert 'evidence-quality/1' in result.eligibility.reasons[0]


def test_an_incomplete_sweep_cannot_bias_the_medoid(tmp_path: Path) -> None:
    # The baseline effort was never stored: the remaining successes would
    # select 18 or 22 N. Under the rule none of them supports.
    statuses = ['success', 'success', 'not_stored', 'success', 'success']
    result = _recommend(tmp_path, [_sweep(1, statuses, EFFORT_VALUES)])
    assert result.source == BASELINE
    assert result.parameters == baseline().parameters
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert sum('incomplete effort sweep (4 of 5' in r for r in reasons) == 4


def test_without_the_rule_the_same_history_changes_the_effort(tmp_path: Path) -> None:
    # The bias the rule removes: policy 2 on the same history moves off 20 N.
    statuses = ['success', 'success', 'invalid_evaluation', 'success', 'success']
    sweeps = [_sweep(1, statuses, EFFORT_VALUES)]
    policy = replace(load_eligibility_policy(_policy(tmp_path, sweeps)), quality=None)
    result = _recommend(tmp_path, sweeps, policy)
    assert result.source == MEMORY and result.parameters.initial_effort != 20.0


def test_an_invalid_evaluation_counts_as_neither_success_nor_failure(tmp_path: Path) -> None:
    statuses = ['success', 'success', 'invalid_evaluation', 'success', 'success']
    result = _recommend(tmp_path, [_sweep(1, statuses, EFFORT_VALUES)])
    assert result.source == BASELINE
    assert result.eligibility is not None and not result.eligibility.negative
    (invalid,) = [e for e in result.eligibility.entries if e.parameters.initial_effort == 20.0]
    assert invalid.role == 'rejected' and 'invalid evaluation' in invalid.reasons[0]


def test_a_failure_of_an_incomplete_sweep_stays_negative_evidence(tmp_path: Path) -> None:
    complete = _sweep(1, ['success'] * 3, (20.0,) * 3)
    incomplete = _sweep(11, ['failure', 'not_stored'], (20.0, 22.0))
    result = _recommend(tmp_path, [complete, incomplete])
    assert result.source == BASELINE
    assert 'conflicting negative evidence' in result.reasons[0]
    assert result.eligibility is not None and len(result.eligibility.negative) == 1


def test_an_experience_absent_from_the_index_never_supports(tmp_path: Path) -> None:
    indexed = _sweep(1, ['success'] * 2, (20.0, 20.0))
    policy = load_eligibility_policy(_policy(tmp_path, [indexed]))
    unindexed = [(trial(n, effort=20.0), 'success') for n in (5, 6, 7)]
    result = _recommend(tmp_path, [indexed, unindexed], policy)
    assert result.source == BASELINE
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert sum('not in the evidence-quality index' in r for r in reasons) == 3


def test_a_changed_index_is_refused(tmp_path: Path) -> None:
    path = _policy(tmp_path, [_sweep(1, ['success'] * 5, EFFORT_VALUES)])
    (tmp_path / 'index.json').write_text('{}', encoding='utf-8')
    with pytest.raises(EligibilityPolicyError, match='SHA-256'):
        load_eligibility_policy(path)


def test_malformed_indexes_are_refused(tmp_path: Path) -> None:
    path = tmp_path / 'index.json'
    path.write_text(json.dumps({'schema': 'x', 'rule': RULE}), encoding='utf-8')
    with pytest.raises(EvidenceQualityError, match='schema'):
        load_evidence_quality(path)
    path.write_text(
        json.dumps(
            {
                'schema': 'memory-evidence-quality/1',
                'rule': RULE,
                'sweeps': {'s': {'gripper': 'g', 'statuses': {'16': 'assumed_success'}}},
            }
        ),
        encoding='utf-8',
    )
    with pytest.raises(EvidenceQualityError, match='unknown statuses'):
        load_evidence_quality(path)


@pytest.mark.parametrize(
    'changes',
    [
        {'status': 'provisional'},
        {'selections': []},
        {'version': 'memory-eligibility/9'},
        {'extra': 1},
    ],
)
def test_malformed_policies_are_refused(tmp_path: Path, changes: dict[str, object]) -> None:
    path = _policy(tmp_path, [_sweep(1, ['success'] * 5, EFFORT_VALUES)], **changes)
    with pytest.raises(EligibilityPolicyError):
        load_eligibility_policy(path)


def test_the_policy_refuses_an_unpinned_selection(tmp_path: Path) -> None:
    sweeps = [_sweep(1, ['success'] * 5, EFFORT_VALUES)]
    policy = load_eligibility_policy(_policy(tmp_path, sweeps))
    other = replace(SELECTION, sha256='0' * 64)
    with pytest.raises(EligibilityPolicyError, match='applies to selection'):
        policy.check(other)

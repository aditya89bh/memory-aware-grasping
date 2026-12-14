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
Deterministic top-k ranking with explanations (05A C12).

Historical trials are variants of real trial records (own ids, declared
contexts set by the test); none carries a confirmation, so every outcome
is UNKNOWN, which does not affect the ranking.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import random
from typing import Any

from experience_fixtures import adaptive_experience, conventional_record, SIMULATION
from grasping_control.memory.compatibility import CompatibilityRules
from grasping_control.memory.context import (
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import HistoricalTrial, HistorySnapshot
from grasping_control.memory.outcome import resolve
from grasping_control.memory.retrieval import RetrievalError, RetrievalResult, retrieve
from grasping_control.memory.scoring import GraspQuery
from grasping_control.memory.selection_config import load_selection_config
import pytest

CONFIG = load_selection_config(
    Path(__file__).resolve().parents[1] / 'config/memory_selection.yaml'
)
FRANKA = adaptive_experience('franka_hand')
ROBOTIQ = adaptive_experience('robotiq_2f85')
D = ContextSource.DECLARED
DECISION = FRANKA.recorded_at + 10 * 86400.0


def _variant(
    number: int, mass: float | None, base: Experience = FRANKA, finished: float | None = None
) -> Experience:
    objects = {'shape': ContextValue(D, 'cylinder')}
    if mass is not None:
        objects['mass_kg'] = ContextValue(D, mass, 'kg')
    objects['contact_aperture_m'] = base.object_context.get('contact_aperture_m')
    started = base.recorded_at + number
    execution = replace(
        base.execution,
        started_at=started,
        finished_at=started + 1.0 if finished is None else finished,
    )
    return replace(
        base,
        experience_id=f'exp-{number:032x}',
        trial_ref=f'trial-{number:024x}',
        recorded_at=started,
        execution=execution,
        object_context=object_context(**objects),
        environment_context=environment_context(
            execution=base.environment_context.get('execution')
        ),
    )


def _history(*experiences: Experience) -> HistorySnapshot:
    trials = tuple(
        HistoricalTrial(e, e.recorded_at + 2.0, (), resolve(e, [])) for e in experiences
    )
    return HistorySnapshot(DECISION, None, trials)


QUERY = GraspQuery(
    FRANKA.hardware,
    object_context(shape=ContextValue(D, 'cylinder'), mass_kg=ContextValue(D, 0.25, 'kg')),
    environment_context(),
    DECISION,
)


def _ids(result: RetrievalResult) -> list[str]:
    return [r.experience_id for r in result.retrieved]


def test_the_top_five_compatible_trials_are_retrieved_by_score() -> None:
    masses = [0.25, 0.27, 0.29, 0.31, 0.33, 0.35, 0.37]  # decreasing similarity
    experiences = [_variant(n, m) for n, m in enumerate(masses, start=1)]
    result = retrieve(QUERY, _history(*reversed(experiences)), CONFIG)
    assert _ids(result) == [e.experience_id for e in experiences[:5]]
    assert [r.rank for r in result.retrieved] == [1, 2, 3, 4, 5]
    scores = [r.score.score for r in result.retrieved]
    assert scores == sorted(scores, reverse=True)
    beyond = [r for r in result.rejected if r.stage == 'ranking']
    assert [(r.experience_id, r.rank) for r in beyond] == [
        (experiences[5].experience_id, 6),
        (experiences[6].experience_id, 7),
    ]
    assert 'beyond the top 5' in beyond[0].reasons[0]


def test_incompatible_trials_are_rejected_with_their_checks() -> None:
    robotiq = _variant(9, 0.25, base=ROBOTIQ)
    result = retrieve(QUERY, _history(_variant(1, 0.25), robotiq), CONFIG)
    assert _ids(result) == [_variant(1, 0.25).experience_id]
    (rejected,) = result.rejected
    assert rejected.stage == 'compatibility'
    assert any('no cross-gripper transfer' in r for r in rejected.reasons)


def test_ties_break_by_coverage_then_recency_then_id() -> None:
    full = _variant(1, 0.25)  # score 0.35 (shape + mass), coverage 0.35
    # Same score with less coverage is impossible (missing scores 0), so the
    # coverage tie-break orders equal scores with different coverage:
    other_mass = _variant(2, 0.45)  # mass compared but 0: score 0.15, coverage 0.35
    no_mass = _variant(3, None)  # mass missing: score 0.15, coverage 0.15
    result = retrieve(QUERY, _history(no_mass, other_mass, full), CONFIG)
    assert _ids(result) == [full.experience_id, other_mass.experience_id, no_mass.experience_id]
    # Equal score and coverage: the most recent finish first, then the id.
    older = _variant(4, 0.25, finished=FRANKA.recorded_at + 100.0)
    newer = _variant(5, 0.25, finished=FRANKA.recorded_at + 200.0)
    same_a = _variant(6, 0.25, finished=FRANKA.recorded_at + 300.0)
    same_b = replace(same_a, experience_id='exp-' + 'f' * 32, trial_ref='trial-' + 'f' * 24)
    result = retrieve(QUERY, _history(older, same_b, newer, same_a), CONFIG)
    assert _ids(result) == [
        same_a.experience_id,
        same_b.experience_id,
        newer.experience_id,
        older.experience_id,
    ]


def test_the_ranking_does_not_depend_on_storage_order() -> None:
    experiences = [_variant(n, 0.25 + 0.01 * (n % 3)) for n in range(1, 12)]
    expected = _ids(retrieve(QUERY, _history(*experiences), CONFIG))
    generator = random.Random(5)
    for _ in range(10):
        shuffled = list(experiences)
        generator.shuffle(shuffled)
        assert _ids(retrieve(QUERY, _history(*shuffled), CONFIG)) == expected


def test_conventional_and_adaptive_trials_rank_together_on_one_gripper() -> None:
    conventional = _variant(2, 0.25, base=convert(conventional_record(), SIMULATION))
    result = retrieve(QUERY, _history(_variant(1, 0.30), conventional), CONFIG)
    assert _ids(result) == [conventional.experience_id, _variant(1, 0.30).experience_id]
    assert result.retrieved[0].compatibility.policy.policy == 'conventional'
    only_adaptive = CompatibilityRules(accepted_policies=('adaptive', 'memory_aware'))
    result = retrieve(QUERY, _history(_variant(1, 0.30), conventional), CONFIG, only_adaptive)
    assert _ids(result) == [_variant(1, 0.30).experience_id]
    assert result.rejected[0].reasons == ('policy conventional not accepted',)


def test_each_retrieved_experience_is_explained() -> None:
    result = retrieve(QUERY, _history(_variant(1, 0.27)), CONFIG)
    record: Any = result.retrieved[0].to_dict()
    assert record['rank'] == 1 and record['score'] == pytest.approx(0.15 + 0.2 * 0.9)
    assert record['coverage'] == pytest.approx(0.35)
    assert set(record['missing']) == {
        'grip_width_m',
        'friction',
        'expected_load',
        'material',
        'category',
    }
    contributions = {c['attribute']: c['contribution'] for c in record['components']}
    assert contributions['mass_kg'] == pytest.approx(0.18)
    assert record['evidence']['class'] == 'none' and record['evidence']['admissible'] is False
    assert record['compatibility']['compatible'] is True
    assert record['reasons'][0].startswith('rank 1 of 1 compatible')


def test_the_retrieval_record_names_everything_that_produced_it() -> None:
    record: Any = retrieve(QUERY, _history(_variant(1, 0.27)), CONFIG).to_dict()
    assert record['version'] == 'memory-retrieval/1'
    assert record['scoring'] == 'structured-similarity/1'
    assert record['config']['version'] == CONFIG.version and record['k'] == 5
    assert record['compatibility_rules']['version'] == 'hardware-compatibility/1'
    assert record['history']['decision_time'] == DECISION
    assert record['query']['decision_time'] == DECISION


def test_an_inconsistent_history_is_refused() -> None:
    with pytest.raises(RetrievalError, match='decision time'):
        retrieve(replace(QUERY, decision_time=DECISION + 1.0), _history(), CONFIG)
    current = replace(QUERY, trial_ref=FRANKA.trial_ref)
    with pytest.raises(RetrievalError, match='exclude'):
        retrieve(current, _history(), CONFIG)
    leaked = replace(_history(FRANKA), current_trial_ref=FRANKA.trial_ref)
    with pytest.raises(RetrievalError, match='own history'):
        retrieve(current, leaked, CONFIG)


def test_an_empty_history_retrieves_nothing() -> None:
    result = retrieve(QUERY, _history(), CONFIG)
    assert result.retrieved == () and result.rejected == ()

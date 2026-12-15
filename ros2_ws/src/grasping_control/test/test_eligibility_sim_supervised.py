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
The simulation-supervised eligibility policy (05F C11, ADR 0006).

memory-eligibility/2+sim-supervised changes one thing: a comparable past
trial without confirmed evidence may count by its valid offline
supervisory label. Every decision here runs against a real SQLite store
and the as-of history; the labels are fixtures (memory_fixtures.supervisory),
not evaluator results, and no test is evidence that a parameter works.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path

from grasping_control.memory.confirmation import ConfirmationPolicy
from grasping_control.memory.context import ContextValue
from grasping_control.memory.eligibility import ELIGIBILITY_VERSION
from grasping_control.memory.eligibility_policy import (
    EligibilityPolicyError,
    load_eligibility_policy,
    SIM_SUPERVISED_VERSION,
)
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by
from grasping_control.memory.outcome import ADMISSIBLE, EvidenceClass
from grasping_control.memory.recommendation import BASELINE, MEMORY, recommend, Recommendation
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import (
    baseline,
    confirmed,
    D,
    decision_time,
    FAILURE,
    query,
    SELECTION,
    supervisory,
    trial,
)
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
POLICY_FILE = CONFIG / 'memory_eligibility_sim_supervised.yaml'
POLICY = load_eligibility_policy(POLICY_FILE)
Labelled = Sequence[tuple[Experience, str | None]]  # experience, criterion v2 class


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


def _store(path: Path, entries: Labelled) -> SqliteExperienceStore:
    clock = Clock(0.0)
    store = SqliteExperienceStore(path, clock=clock)
    for experience, classification in entries:
        clock.now = finished_by(experience) + 5.0
        store.insert(experience)
        if classification is not None:
            clock.now += 60.0
            store.submit_supervisory_label(
                supervisory(experience, classification, finished_by(experience) + 30.0)
            )
    return store


def _recommend(
    tmp_path: Path,
    entries: Labelled,
    gripper: str = 'franka_hand',
    supervised: bool = True,
    **objects: ContextValue | None,
) -> Recommendation:
    store = _store(tmp_path / 'memory.db', entries)
    return recommend(
        store,
        query(gripper, **objects),
        baseline(gripper),
        SELECTION,
        policy=POLICY if supervised else None,
    )


def _successes(*trials: Experience) -> list[tuple[Experience, str | None]]:
    return [(t, 'retained') for t in trials]


def _assert_baseline(result: Recommendation, reason: str, gripper: str = 'franka_hand') -> None:
    assert result.source == BASELINE and not result.uses_memory
    assert result.parameters == baseline(gripper).parameters
    assert reason in result.reasons[0], result.reasons


# The policy file -------------------------------------------------------------


def test_the_policy_pins_selection_configuration_1_0_0() -> None:
    assert POLICY.version == SIM_SUPERVISED_VERSION != ELIGIBILITY_VERSION
    assert (POLICY.selection_version, POLICY.selection_sha256) == (
        SELECTION.version,
        SELECTION.sha256,
    )
    POLICY.check(SELECTION)
    gates = SELECTION.eligibility  # unchanged approved values
    assert (gates['min_similarity'], gates['min_coverage']) == (0.75, 0.70)
    assert (gates['min_confirmed_successes'], SELECTION.k) == (3, 5)
    assert gates['initial_effort_band'] == 0.20
    with pytest.raises(EligibilityPolicyError, match='applies to selection'):
        POLICY.check(replace(SELECTION, sha256='0' * 64))


def test_supervised_classes_are_not_admissible_confirmations() -> None:
    assert EvidenceClass.SUPERVISED_SUCCESS not in ADMISSIBLE
    assert EvidenceClass.SUPERVISED_FAILURE not in ADMISSIBLE


@pytest.mark.parametrize(
    ('path', 'value'),
    [
        (('status',), 'provisional'),
        (('version',), 'memory-eligibility/3'),
        (('evidence', 'confirmed'), False),
        (('evidence', 'simulation_supervised', 'criterion_versions'), ['evaluator-retention/1']),
        (('evidence', 'simulation_supervised', 'label_source'), 'hardware'),
    ],
)
def test_malformed_policies_are_refused(
    tmp_path: Path, path: tuple[str, ...], value: object
) -> None:
    data = yaml.safe_load(POLICY_FILE.read_text())
    target = data
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    altered = tmp_path / 'policy.yaml'
    altered.write_text(yaml.safe_dump(data))
    with pytest.raises(EligibilityPolicyError):
        load_eligibility_policy(altered)


def test_a_policy_for_another_selection_falls_back(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes(trial(1), trial(2), trial(3)))
    result = recommend(
        store, query(), baseline(), replace(SELECTION, sha256='1' * 64), policy=POLICY
    )
    _assert_baseline(result, 'memory unavailable: EligibilityPolicyError')


# Original policy unchanged ---------------------------------------------------------


def test_eligibility_1_ignores_supervisory_labels(tmp_path: Path) -> None:
    result = _recommend(tmp_path, _successes(trial(1), trial(2), trial(3)), supervised=False)
    _assert_baseline(result, '0 independent confirmed')
    assert result.eligibility is not None
    assert result.eligibility.version == ELIGIBILITY_VERSION
    assert 'policy' not in result.eligibility.to_dict()
    assert all(e.supervised is None for e in result.eligibility.entries)
    assert result.retrieval is not None
    assert not result.retrieval.history.supervised


# Successes, failures and gates ----------------------------------------------


def test_three_supervised_successes_activate_memory(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials))
    assert result.source == MEMORY
    assert result.parameters == replace(baseline().parameters, initial_effort=22.0)
    eligibility = result.eligibility
    assert eligibility is not None and eligibility.version == SIM_SUPERVISED_VERSION
    record = eligibility.to_dict()
    assert record['policy'] == POLICY.identity()
    supporting = [e.to_dict() for e in eligibility.supporting]
    assert len(supporting) == 3
    assert {e['evidence'] for e in supporting} == {'supervised_success'}
    assert all(str(e['supervisory_label_id']).startswith('sup-') for e in supporting)
    assert 'simulation-supervised success' in eligibility.supporting[0].reasons[0]


def test_two_supervised_successes_are_insufficient(tmp_path: Path) -> None:
    result = _recommend(tmp_path, _successes(trial(1), trial(2)))
    _assert_baseline(result, '2 independent successful trial(s)')


def test_an_invalid_evaluation_is_never_eligible(tmp_path: Path) -> None:
    entries = [*_successes(trial(1), trial(2)), (trial(3), 'invalid_evaluation')]
    result = _recommend(tmp_path, entries)
    _assert_baseline(result, '2 independent successful')
    assert result.eligibility is not None
    (invalid,) = [
        e for e in result.eligibility.entries if e.ranked.experience_id == trial(3).experience_id
    ]
    assert invalid.role == 'rejected' and 'invalid evaluation' in invalid.reasons[0]


def test_an_unlabelled_trial_stays_unknown(tmp_path: Path) -> None:
    entries = [*_successes(trial(1), trial(2)), (trial(3), None)]
    result = _recommend(tmp_path, entries)
    _assert_baseline(result, '2 independent successful')
    assert result.eligibility is not None
    reasons = [r for e in result.eligibility.entries for r in e.reasons]
    assert any('no supervisory label' in r for r in reasons)


def test_a_nearby_supervised_failure_is_conflicting_negative_evidence(tmp_path: Path) -> None:
    entries = [*_successes(trial(1), trial(2), trial(3)), (trial(4), 'lost_during_load')]
    result = _recommend(tmp_path, entries)
    _assert_baseline(result, 'conflicting negative evidence')
    assert result.review is not None
    assert 'simulation-supervised failure' in result.review.findings[0].reason
    assert result.review.findings[0].evidence is EvidenceClass.SUPERVISED_FAILURE


def test_a_distant_supervised_failure_is_only_cautionary(tmp_path: Path) -> None:
    entries = [
        *_successes(*(trial(n, effort=23.0) for n in (1, 2, 3))),
        (trial(4, effort=16.0), 'lost_during_grasp'),
    ]
    result = _recommend(tmp_path, entries)
    assert result.source == MEMORY and result.parameters.initial_effort == 23.0
    assert result.review is not None
    assert [f.verdict for f in result.review.findings] == ['cautionary']


def test_confirmed_evidence_takes_precedence_over_a_label(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    policy = ConfirmationPolicy(
        operators=frozenset({'operator:station_0'}),
        accept_synthetic=True,  # test policy: synthetic fixtures only
    )
    clock = Clock(0.0)
    store = SqliteExperienceStore(tmp_path / 'm.db', clock=clock, confirmation_policy=policy)
    for t in trials:
        clock.now = finished_by(t) + 5.0
        store.insert(t)
        store.submit_supervisory_label(supervisory(t, 'retained', finished_by(t) + 1.0))
    (failure,) = confirmed(trials[2], FAILURE)
    clock.now = failure.received_at + 1.0
    store.submit_confirmation(failure)
    result = recommend(store, query(), baseline(), SELECTION, policy=POLICY)
    _assert_baseline(result, '2 independent successful')
    assert result.eligibility is not None
    (judged,) = [
        e for e in result.eligibility.entries if e.ranked.experience_id == trials[2].experience_id
    ]
    assert judged.role == 'negative' and judged.supervised is None
    assert judged.evidence is EvidenceClass.CONFIRMED_FAILURE


def test_out_of_band_supervised_successes_fall_back(tmp_path: Path) -> None:
    result = _recommend(tmp_path, _successes(*(trial(n, effort=25.0) for n in (1, 2, 3))))
    _assert_baseline(result, '0 independent successful')
    assert result.eligibility is not None
    assert all('outside ±20%' in e.reasons[0] for e in result.eligibility.entries)


def test_low_similarity_supervised_successes_fall_back(tmp_path: Path) -> None:
    other: dict[str, ContextValue | None] = {
        'mass_kg': ContextValue(D, 0.85, 'kg'),
        'shape': ContextValue(D, 'box'),
    }
    result = _recommend(tmp_path, _successes(*(trial(n, objects=other) for n in (1, 2, 3))))
    _assert_baseline(result, 'insufficient evidence')
    assert result.eligibility is not None
    assert all('similarity' in e.reasons[0] for e in result.eligibility.entries)


def test_missing_features_lower_coverage_and_fall_back(tmp_path: Path) -> None:
    result = _recommend(
        tmp_path, _successes(trial(1), trial(2), trial(3)), grip_width_m=None, friction=None
    )
    _assert_baseline(result, 'insufficient evidence')
    assert result.eligibility is not None
    assert all(any('coverage' in r for r in e.reasons) for e in result.eligibility.entries)


def test_the_robotiq_recommends_in_its_native_units(tmp_path: Path) -> None:
    trials = [trial(n, 'robotiq_2f85', effort=2.75) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials), 'robotiq_2f85')
    assert result.uses_memory and result.parameters.initial_effort == 2.75
    assert result.parameters.effort_unit == 'N*m'


def test_another_grippers_labels_are_never_used(tmp_path: Path) -> None:
    result = _recommend(tmp_path, _successes(*(trial(n, 'robotiq_2f85') for n in (1, 2, 3))))
    _assert_baseline(result, 'insufficient evidence')


# As of the decision -----------------------------------------------------------------


def test_the_current_trials_label_never_counts(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    store = _store(tmp_path / 'm.db', _successes(*trials))
    present = replace(query(), trial_ref=trials[0].trial_ref)
    result = recommend(store, present, baseline(), SELECTION, policy=POLICY)
    _assert_baseline(result, '2 independent successful')


def test_labels_generated_after_the_decision_never_count(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    store = SqliteExperienceStore(tmp_path / 'm.db', clock=Clock(finished_by(trials[2]) + 5))
    for t in trials:
        store.insert(t)
    late = decision_time() + 10.0
    for t in trials:
        store.submit_supervisory_label(supervisory(t, 'retained', late))
    result = recommend(store, query(), baseline(), SELECTION, policy=POLICY)
    _assert_baseline(result, '0 independent successful')
    assert result.retrieval is not None and result.retrieval.history.future_labels == 3
    after = replace(query(), decision_time=late + 1.0)
    assert recommend(store, after, baseline(), SELECTION, policy=POLICY).uses_memory

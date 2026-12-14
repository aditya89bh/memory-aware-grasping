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
The memory recommendation and its fallbacks (05A C18).

Every decision is made against a real SQLite store with the as-of
history, as the controller will. Past trials are fixture variants of
real trial records and every confirmation is SYNTHETIC, accepted only by
this test's explicit policy (memory_fixtures). The tests exercise the
decision logic; none is evidence that a recommended parameter works.

Every fallback must leave the frozen adaptive baseline unchanged.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import replace
import json
from pathlib import Path
import sqlite3

from grasping_control.memory.confirmation import Confirmation, ConfirmationPolicy
from grasping_control.memory.context import ContextValue
from grasping_control.memory.evidence import MeasurementValidity
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by
from grasping_control.memory.recommendation import BASELINE, MEMORY, recommend, Recommendation
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import (
    baseline,
    BASES,
    confirmed,
    D,
    decision_time,
    FAILURE,
    query,
    SELECTION,
    SUCCESS,
    trial,
)
import pytest

Entries = Sequence[tuple[Experience, Sequence[Confirmation]]]
POLICY = ConfirmationPolicy(
    operators=frozenset(f'operator:station_{n}' for n in range(3)),
    accept_synthetic=True,  # test policy: synthetic fixtures only
)


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


def _store(
    path: Path, entries: Entries, policy: ConfirmationPolicy = POLICY
) -> SqliteExperienceStore:
    clock = Clock(0.0)
    store = SqliteExperienceStore(path, clock=clock, confirmation_policy=policy)
    for experience, confirmations in entries:
        clock.now = finished_by(experience) + 5.0
        store.insert(experience)
        for confirmation in confirmations:
            clock.now = max(clock.now, confirmation.received_at + 1.0)
            store.submit_confirmation(confirmation)
    return store


def _recommend(
    tmp_path: Path,
    entries: Entries,
    gripper: str = 'franka_hand',
    policy: ConfirmationPolicy = POLICY,
    **objects: ContextValue | None,
) -> Recommendation:
    store = _store(tmp_path / 'memory.db', entries, policy)
    return recommend(store, query(gripper, **objects), baseline(gripper), SELECTION)


def _successes(*trials: Experience) -> list[tuple[Experience, tuple[Confirmation, ...]]]:
    return [(t, confirmed(t, SUCCESS)) for t in trials]


def _assert_baseline(result: Recommendation, reason: str, gripper: str = 'franka_hand') -> None:
    frozen = baseline(gripper)
    assert result.source == BASELINE and not result.uses_memory
    assert result.parameters == frozen.parameters  # unchanged, every field
    assert result.baseline == frozen
    assert result.experience_id is None
    assert reason in result.reasons[0], result.reasons


def test_empty_memory_falls_back(tmp_path: Path) -> None:
    result = _recommend(tmp_path, [])
    _assert_baseline(result, 'insufficient evidence')
    assert result.retrieval is not None and result.retrieval.retrieved == ()


def test_unknown_only_memory_falls_back(tmp_path: Path) -> None:
    result = _recommend(tmp_path, [(trial(n), ()) for n in range(1, 8)])
    _assert_baseline(result, 'insufficient evidence')
    assert result.eligibility is not None and len(result.eligibility.entries) == 5


def test_two_successes_are_insufficient(tmp_path: Path) -> None:
    _assert_baseline(
        _recommend(tmp_path, _successes(trial(1), trial(2))), '2 independent confirmed'
    )


def test_low_similarity_falls_back(tmp_path: Path) -> None:
    other: dict[str, ContextValue | None] = {
        'mass_kg': ContextValue(D, 0.85, 'kg'),
        'shape': ContextValue(D, 'box'),
    }
    trials = [trial(n, objects=other) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials))
    _assert_baseline(result, 'insufficient evidence')
    assert result.eligibility is not None
    assert all('similarity' in e.reasons[0] for e in result.eligibility.entries)


def test_low_coverage_falls_back(tmp_path: Path) -> None:
    # The query declares neither grip width nor friction: coverage 0.55.
    result = _recommend(
        tmp_path, _successes(trial(1), trial(2), trial(3)), grip_width_m=None, friction=None
    )
    _assert_baseline(result, 'insufficient evidence')
    assert result.eligibility is not None
    assert all(any('coverage' in r for r in e.reasons) for e in result.eligibility.entries)


def test_conflicting_confirmations_fall_back(tmp_path: Path) -> None:
    entries = [(t, confirmed(t, SUCCESS, FAILURE)) for t in (trial(1), trial(2), trial(3))]
    _assert_baseline(_recommend(tmp_path, entries), 'insufficient evidence')


def test_a_nearby_confirmed_failure_falls_back(tmp_path: Path) -> None:
    failure = trial(4)
    entries = [*_successes(trial(1), trial(2), trial(3)), (failure, confirmed(failure, FAILURE))]
    result = _recommend(tmp_path, entries)
    _assert_baseline(result, 'conflicting negative evidence')
    assert result.selection is not None and result.selection.chosen is not None


def test_invalid_observations_fall_back(tmp_path: Path) -> None:
    invalid = MeasurementValidity(10, 0, 10, 'invalid', True)
    trials = [replace(trial(n), measurement_validity=invalid) for n in (1, 2, 3)]
    _assert_baseline(_recommend(tmp_path, _successes(*trials)), 'insufficient evidence')


def test_another_grippers_experience_is_never_used(tmp_path: Path) -> None:
    robotiq = [trial(n, 'robotiq_2f85') for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*robotiq))
    _assert_baseline(result, 'insufficient evidence')
    assert result.retrieval is not None and result.retrieval.retrieved == ()
    assert {r.stage for r in result.retrieval.rejected} == {'compatibility'}


def test_out_of_band_efforts_fall_back(tmp_path: Path) -> None:
    trials = [trial(n, effort=25.0) for n in (1, 2, 3)]  # beyond +20 % of 20 N
    _assert_baseline(_recommend(tmp_path, _successes(*trials)), 'insufficient evidence')


def test_an_unbounded_parameter_change_falls_back(tmp_path: Path) -> None:
    trials = [trial(n, contact_speed=0.04) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials))
    _assert_baseline(result, 'outside the validated limits: contact_speed')
    assert result.constraints is not None and result.constraints.candidate is not None


def test_unauthorised_confirmations_are_never_evidence(tmp_path: Path) -> None:
    result = _recommend(
        tmp_path, _successes(trial(1), trial(2), trial(3)), policy=ConfirmationPolicy()
    )
    _assert_baseline(result, 'insufficient evidence')


def test_a_database_failure_falls_back(tmp_path: Path) -> None:
    store = _store(tmp_path / 'memory.db', _successes(trial(1), trial(2), trial(3)))
    with sqlite3.connect(tmp_path / 'memory.db') as connection:
        connection.execute('DROP TABLE confirmations')
    result = recommend(store, query(), baseline(), SELECTION)
    _assert_baseline(result, 'memory unavailable: StoreError: read failed')
    assert result.retrieval is None


def test_an_unreadable_history_source_falls_back() -> None:
    class Broken:
        def __getattr__(self, name: str) -> Callable[..., object]:
            def fail(*_args: object, **_kwargs: object) -> object:
                raise OSError('disk unavailable')

            return fail

    result = recommend(Broken(), query(), baseline(), SELECTION)  # type: ignore[arg-type]
    _assert_baseline(result, 'memory unavailable: OSError: disk unavailable')


def test_three_confirmed_successes_activate_memory(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials))
    assert result.source == MEMORY and result.uses_memory
    assert result.parameters.initial_effort == 22.0
    assert result.parameters == replace(baseline().parameters, initial_effort=22.0)
    assert result.experience_id == trials[2].experience_id  # tie: the most recent


def test_the_robotiq_activates_in_its_native_units(tmp_path: Path) -> None:
    trials = [trial(n, 'robotiq_2f85', effort=2.8) for n in (1, 2, 3)]
    result = _recommend(tmp_path, _successes(*trials), 'robotiq_2f85')
    assert result.uses_memory and result.parameters.initial_effort == 2.8
    assert result.parameters.effort_unit == 'N*m'


def test_robotiq_fallbacks_keep_its_baseline(tmp_path: Path) -> None:
    result = _recommend(tmp_path, [(trial(1, 'robotiq_2f85'), ())], 'robotiq_2f85')
    _assert_baseline(result, 'insufficient evidence', 'robotiq_2f85')


def test_the_present_trial_is_never_its_own_evidence(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    store = _store(tmp_path / 'memory.db', _successes(*trials))
    present = replace(query(), trial_ref=trials[0].trial_ref)
    result = recommend(store, present, baseline(), SELECTION)
    _assert_baseline(result, '2 independent confirmed')
    assert result.retrieval is not None
    assert result.retrieval.history.excluded == {'current_trial': 1}


def test_later_confirmations_are_never_evidence(tmp_path: Path) -> None:
    trials = [trial(n, effort=22.0) for n in (1, 2, 3)]
    store = _store(tmp_path / 'memory.db', _successes(*trials))
    early = replace(query(), decision_time=finished_by(trials[2]) + 1.0)
    result = recommend(store, early, baseline(), SELECTION)
    _assert_baseline(result, 'insufficient evidence')  # trial 3's confirmation came later


def test_recommendations_are_deterministic(tmp_path: Path) -> None:
    trials = [trial(n, effort=e) for n, e in ((1, 18.0), (2, 21.0), (3, 22.0), (4, 19.0))]
    (tmp_path / 'a').mkdir()
    (tmp_path / 'b').mkdir()
    first = _recommend(tmp_path / 'a', _successes(*trials))
    again = _recommend(tmp_path / 'b', _successes(*reversed(trials)))  # stored in reverse
    assert first.uses_memory and first.parameters == again.parameters
    assert first.experience_id == again.experience_id
    assert _json(first) == _json(again)


def test_the_decision_is_recorded(tmp_path: Path) -> None:
    result = _recommend(tmp_path, [])
    recorded = result.to_dict()
    assert recorded['version'] == 'memory-recommendation/1'
    assert recorded['source'] == 'adaptive_frozen'
    assert recorded['config'] == SELECTION.identity()
    json.dumps(recorded)  # JSON-compatible


def test_a_baseline_for_other_hardware_is_a_programming_error(tmp_path: Path) -> None:
    store = _store(tmp_path / 'memory.db', [])
    with pytest.raises(ValueError, match='baseline is for robotiq_2f85'):
        recommend(store, query(), baseline('robotiq_2f85'), SELECTION)
    with pytest.raises(ValueError, match='category'):
        recommend(store, query(category=ContextValue(D, 'large')), baseline(), SELECTION)


def test_fixtures_decide_after_every_trial() -> None:
    assert decision_time() > max(finished_by(trial(n)) for n in range(1, 8))
    assert BASES['franka_hand'].hardware.gripper_id == 'franka_hand'


def _json(result: Recommendation) -> str:
    recorded = result.to_dict()
    retrieval = recorded['retrieval']
    assert isinstance(retrieval, dict)
    retrieval.pop('history', None)  # stored times differ between the two stores
    return json.dumps(recorded, sort_keys=True, default=str)

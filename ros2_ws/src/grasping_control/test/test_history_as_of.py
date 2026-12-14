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
As-of historical retrieval (05A C08): no future and no same-trial leakage.

Experiences come from real application trial records; confirmations are
SYNTHETIC fixtures (confirmation_fixtures), labelled as such.
"""

from __future__ import annotations

from pathlib import Path

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_experience, historical_database
from grasping_control.memory.confirmation import ConfirmationPolicy, ConfirmedOutcome
from grasping_control.memory.history import (
    finished_by,
    history_as_of,
    HistoryError,
    HistorySnapshot,
)
from grasping_control.memory.outcome import EvidenceClass
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
import pytest

FRANKA = adaptive_experience('franka_hand')
ROBOTIQ = adaptive_experience('robotiq_2f85')
FINISHED = finished_by(FRANKA)
POLICY = ConfirmationPolicy(
    operators=frozenset({'operator:test_station', 'operator:second_station'}),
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


@pytest.fixture
def clock() -> Clock:
    return Clock(FINISHED + 10.0)


@pytest.fixture
def store(tmp_path: Path, clock: Clock) -> SqliteExperienceStore:
    return SqliteExperienceStore(tmp_path / 'm.db', clock=clock, confirmation_policy=POLICY)


def _ids(snapshot: HistorySnapshot) -> list[str]:
    return [t.experience.experience_id for t in snapshot.trials]


def test_an_experience_stored_after_the_decision_is_not_history(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    store.insert(FRANKA)  # stored at FINISHED + 10
    before = history_as_of(store, FINISHED + 5.0)
    assert _ids(before) == [] and before.excluded == {'stored_after_decision': 1}
    after = history_as_of(store, FINISHED + 10.0)
    assert _ids(after) == [FRANKA.experience_id] and after.excluded == {}


def test_a_trial_that_had_not_finished_is_not_history(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    clock.now = FRANKA.recorded_at  # stored early (an out-of-order clock)
    store.insert(FRANKA)
    snapshot = history_as_of(store, FINISHED - 0.001)
    assert _ids(snapshot) == [] and snapshot.excluded == {'finished_after_decision': 1}
    assert _ids(history_as_of(store, FINISHED)) == [FRANKA.experience_id]


def test_the_current_trial_is_never_its_own_history(store: SqliteExperienceStore) -> None:
    store.insert(FRANKA)
    store.insert(ROBOTIQ)
    late = FINISHED + 3600.0
    snapshot = history_as_of(store, late, current_trial_ref=FRANKA.trial_ref)
    assert FRANKA.experience_id not in _ids(snapshot)
    assert snapshot.excluded == {'current_trial': 1}


def test_a_later_confirmation_does_not_change_an_earlier_decision(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    store.insert(FRANKA)
    decision = FINISHED + 100.0
    clock.now = FINISHED + 200.0  # the confirmation is stored after the decision ...
    confirmation = synthetic_confirmation(FRANKA, delay_s=50.0)  # ... though received before
    store.submit_confirmation(confirmation)
    earlier = history_as_of(store, decision)
    assert earlier.trials[0].confirmations == ()
    assert earlier.trials[0].resolution.evidence_class is EvidenceClass.NONE
    assert earlier.future_confirmations == 1
    later = history_as_of(store, clock.now)
    assert later.trials[0].confirmations == (confirmation,)
    assert later.trials[0].resolution.evidence_class is EvidenceClass.CONFIRMED_SUCCESS


def test_a_confirmation_received_after_the_decision_is_future(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    store.insert(FRANKA)
    clock.now = FINISHED + 10_000.0
    store.submit_confirmation(synthetic_confirmation(FRANKA, delay_s=1000.0))
    # Stored and decided long after, but the arrival time is what matters too.
    snapshot = history_as_of(store, FINISHED + 999.0)
    assert snapshot.trials[0].confirmations == () and snapshot.future_confirmations == 1


def test_an_amendment_after_the_decision_leaves_the_original_standing(
    store: SqliteExperienceStore, clock: Clock
) -> None:
    store.insert(FRANKA)
    first = synthetic_confirmation(FRANKA, delay_s=20.0)
    clock.now = FINISHED + 30.0
    store.submit_confirmation(first)
    amendment = synthetic_confirmation(
        FRANKA, ConfirmedOutcome.FAILURE, delay_s=400.0, amends=first.confirmation_id
    )
    clock.now = FINISHED + 500.0
    store.submit_confirmation(amendment)
    then = history_as_of(store, FINISHED + 100.0).trials[0].resolution
    now = history_as_of(store, FINISHED + 500.0).trials[0].resolution
    assert then.evidence_class is EvidenceClass.CONFIRMED_SUCCESS
    assert now.evidence_class is EvidenceClass.CONFIRMED_FAILURE
    assert now.superseded == (first.confirmation_id,)


def test_the_selection_filters_the_history(store: SqliteExperienceStore) -> None:
    store.insert(FRANKA)
    store.insert(ROBOTIQ)
    late = max(FINISHED, finished_by(ROBOTIQ)) + 100.0
    franka = history_as_of(store, late, ExperienceFilter(gripper_id='franka_hand'))
    assert _ids(franka) == [FRANKA.experience_id]


def test_migrated_history_uses_its_start_and_duration(tmp_path: Path) -> None:
    path = historical_database(tmp_path / 'history.db')
    with SqliteExperienceStore(path) as store:
        experiences = store.find(ExperienceFilter())
        assert all(e.execution.finished_at is None for e in experiences)
        last = max(finished_by(e) for e in experiences)
        inserted = max(t for _, t in store.find_as_of(ExperienceFilter(), float('inf')))
        decision = max(last, inserted)
        assert len(history_as_of(store, decision).trials) == len(experiences)
        first = min(experiences, key=finished_by)
        earliest = history_as_of(store, finished_by(first) - 0.001)
        assert first.experience_id not in _ids(earliest)


def test_the_snapshot_summary_is_auditable(store: SqliteExperienceStore) -> None:
    store.insert(FRANKA)
    summary = history_as_of(store, FINISHED + 50.0, current_trial_ref='trial-' + '0' * 24)
    record = summary.to_dict()
    assert record['version'] == 'as-of-history/1'
    assert record['experience_ids'] == [FRANKA.experience_id]
    assert record['current_trial_ref'] == 'trial-' + '0' * 24


def test_the_decision_time_is_finite(store: SqliteExperienceStore) -> None:
    with pytest.raises(HistoryError):
        history_as_of(store, float('nan'))

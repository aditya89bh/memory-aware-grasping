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
Delayed confirmation storage (05A C06): auditable, append-only amendments.

Every confirmation here is a SYNTHETIC fixture (confirmation_fixtures),
accepted only because the test policy explicitly accepts synthetic
confirmations; they are not observations of the trials.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
import sqlite3
from typing import Any

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_experience
from grasping_control.memory.confirmation import (
    Authentication,
    ConfirmationKind,
    ConfirmationPolicy,
    ConfirmedOutcome,
    GraspCausality,
)
from grasping_control.memory.sqlite_store import (
    ConfirmationStatus,
    SqliteExperienceStore,
)
from grasping_control.memory.store import IntegrityError
import pytest

FRANKA = adaptive_experience('franka_hand')
ROBOTIQ = adaptive_experience('robotiq_2f85')
NOW = (FRANKA.execution.finished_at or FRANKA.recorded_at) + 3600.0
POLICY = ConfirmationPolicy(
    operators=frozenset({'operator:test_station', 'operator:second_station'}),
    tasks=frozenset({'task:place_monitor'}),
    accept_synthetic=True,  # test policy: synthetic fixtures only
)
STORED, ALREADY, REJECTED = (
    ConfirmationStatus.STORED,
    ConfirmationStatus.ALREADY_STORED,
    ConfirmationStatus.REJECTED,
)


class Clock:
    """A wall clock that advances one second per reading."""

    def __init__(self) -> None:
        """Start an hour after the trials."""
        self.now = NOW

    def __call__(self) -> float:
        self.now += 1.0
        return self.now


def _store(
    path: Path,
    policy: ConfirmationPolicy = POLICY,
    fault: Callable[[str], None] | None = None,
) -> SqliteExperienceStore:
    store = SqliteExperienceStore(path, fault, Clock(), policy)
    store.insert(FRANKA)
    store.insert(ROBOTIQ)
    return store


@pytest.fixture
def path(tmp_path: Path) -> Path:
    return tmp_path / 'experiences.db'


def _rows(path: Path, sql: str) -> list[tuple[Any, ...]]:
    with sqlite3.connect(path) as raw:
        return raw.execute(sql).fetchall()


# -- storing ------------------------------------------------------------------------


def test_a_delayed_confirmation_is_stored_beside_the_unchanged_experience(path: Path) -> None:
    with _store(path) as store:
        confirmation = synthetic_confirmation(FRANKA, delay_s=1800.0)
        receipt = store.submit_confirmation(confirmation)
        assert (receipt.status, receipt.confirmation_id) == (
            STORED,
            confirmation.confirmation_id,
        )
        stored = store.confirmations(FRANKA.trial_ref)
        assert [s.confirmation for s in stored] == [confirmation]
        assert stored[0].policy_version == POLICY.version
        assert stored[0].stored_at > confirmation.received_at - 1.0
        assert store.get(FRANKA.experience_id) == FRANKA  # original evidence untouched
        assert store.confirmations(ROBOTIQ.trial_ref) == []


def test_a_confirmation_payload_is_accepted_as_a_mapping(path: Path) -> None:
    with _store(path) as store:
        confirmation = synthetic_confirmation(FRANKA)
        receipt = store.submit_confirmation(confirmation.to_dict())
        assert receipt.status is STORED
        assert store.confirmations()[0].confirmation == confirmation


def test_the_identical_confirmation_again_changes_nothing(path: Path) -> None:
    with _store(path) as store:
        confirmation = synthetic_confirmation(FRANKA)
        assert store.submit_confirmation(confirmation).status is STORED
        assert store.submit_confirmation(confirmation).status is ALREADY
        assert len(store.confirmations()) == 1
        assert store.confirmation_rejections() == []


def test_a_repeated_agreeing_confirmation_is_kept_as_its_own_record(path: Path) -> None:
    with _store(path) as store:
        first = synthetic_confirmation(FRANKA, delay_s=60.0)
        again = synthetic_confirmation(FRANKA, delay_s=120.0)
        assert store.submit_confirmation(first).status is STORED
        assert store.submit_confirmation(again).status is STORED
        assert [s.confirmation for s in store.confirmations()] == [first, again]


def test_independent_kinds_and_sources_are_stored_side_by_side(path: Path) -> None:
    with _store(path) as store:
        operator = synthetic_confirmation(FRANKA)
        task = synthetic_confirmation(
            FRANKA, kind=ConfirmationKind.TASK_LEVEL, source_id='task:place_monitor'
        )
        assert store.submit_confirmation(operator).status is STORED
        assert store.submit_confirmation(task).status is STORED
        kinds = [s.confirmation.kind for s in store.confirmations(FRANKA.trial_ref)]
        assert kinds == [ConfirmationKind.OPERATOR, ConfirmationKind.TASK_LEVEL]


# -- conflicts and amendments -------------------------------------------------------


def test_a_source_cannot_silently_contradict_itself(path: Path) -> None:
    with _store(path) as store:
        success = synthetic_confirmation(FRANKA, delay_s=60.0)
        failure = synthetic_confirmation(FRANKA, ConfirmedOutcome.FAILURE, delay_s=120.0)
        assert store.submit_confirmation(success).status is STORED
        receipt = store.submit_confirmation(failure)
        assert (receipt.status, receipt.reason) == (REJECTED, 'contradicts_without_amendment')
        assert [s.confirmation for s in store.confirmations()] == [success]
        (rejection,) = store.confirmation_rejections()
        assert rejection.confirmation_id == failure.confirmation_id
        assert rejection.payload == failure.canonical_json()


def test_an_amendment_is_a_new_record_and_keeps_the_history(path: Path) -> None:
    with _store(path) as store:
        success = synthetic_confirmation(FRANKA, delay_s=60.0)
        store.submit_confirmation(success)
        amendment = synthetic_confirmation(
            FRANKA, ConfirmedOutcome.FAILURE, delay_s=120.0, amends=success.confirmation_id
        )
        assert store.submit_confirmation(amendment).status is STORED
        history = [s.confirmation for s in store.confirmations(FRANKA.trial_ref)]
        assert history == [success, amendment]  # nothing overwritten
        # The amended confirmation is no longer standing: a second amendment of it is refused.
        fork = synthetic_confirmation(FRANKA, delay_s=180.0, amends=success.confirmation_id)
        receipt = store.submit_confirmation(fork)
        assert (receipt.status, receipt.reason) == (REJECTED, 'invalid_amendment')
        # The amendment itself can be amended in turn.
        again = synthetic_confirmation(FRANKA, delay_s=240.0, amends=amendment.confirmation_id)
        assert store.submit_confirmation(again).status is STORED


def test_only_the_same_source_amends_a_confirmation(path: Path) -> None:
    with _store(path) as store:
        original = synthetic_confirmation(FRANKA, delay_s=60.0)
        store.submit_confirmation(original)
        other = synthetic_confirmation(
            FRANKA,
            ConfirmedOutcome.FAILURE,
            delay_s=120.0,
            source_id='operator:second_station',
            amends=original.confirmation_id,
        )
        receipt = store.submit_confirmation(other)
        assert (receipt.status, receipt.reason) == (REJECTED, 'invalid_amendment')
        unknown = synthetic_confirmation(FRANKA, delay_s=120.0, amends='conf-' + '0' * 32)
        assert store.submit_confirmation(unknown).reason == 'invalid_amendment'


def test_different_sources_may_disagree_and_both_are_kept(path: Path) -> None:
    with _store(path) as store:
        success = synthetic_confirmation(FRANKA, delay_s=60.0)
        failure = synthetic_confirmation(
            FRANKA,
            ConfirmedOutcome.FAILURE,
            delay_s=120.0,
            source_id='operator:second_station',
        )
        assert store.submit_confirmation(success).status is STORED
        assert store.submit_confirmation(failure).status is STORED  # resolved later (C07)
        assert len(store.confirmations(FRANKA.trial_ref)) == 2


def test_stored_confirmations_are_append_only(path: Path) -> None:
    with _store(path) as store:
        store.submit_confirmation(synthetic_confirmation(FRANKA))
    with sqlite3.connect(path) as raw:
        with pytest.raises(sqlite3.DatabaseError, match='append-only'):
            raw.execute("UPDATE confirmations SET outcome = 'failure'")
        with pytest.raises(sqlite3.DatabaseError, match='append-only'):
            raw.execute('DELETE FROM confirmations')


def test_deleting_an_experience_keeps_its_confirmations(path: Path) -> None:
    with _store(path) as store:
        store.submit_confirmation(synthetic_confirmation(FRANKA))
        assert store.delete(FRANKA.experience_id, 'test: remove the experience')
        assert len(store.confirmations(FRANKA.trial_ref)) == 1


# -- refusals -----------------------------------------------------------------------


@pytest.mark.parametrize(
    ('policy', 'changes', 'reason'),
    [
        (ConfirmationPolicy(), {}, 'unauthorised'),  # the default authorises no source
        (POLICY, {'source_id': 'operator:visitor'}, 'unauthorised'),
        (POLICY, {'kind': ConfirmationKind.TASK_LEVEL}, 'unauthorised'),  # not a task source
        (replace(POLICY, accept_synthetic=False), {}, 'unauthorised'),
        (
            replace(POLICY, authentications=frozenset({Authentication.AUTHENTICATED})),
            {},
            'unauthorised',
        ),
    ],
)
def test_unauthorised_confirmations_are_refused_and_recorded(
    path: Path, policy: ConfirmationPolicy, changes: dict[str, Any], reason: str
) -> None:
    with _store(path, policy) as store:
        confirmation = synthetic_confirmation(FRANKA, **changes)
        receipt = store.submit_confirmation(confirmation)
        assert (receipt.status, receipt.reason) == (REJECTED, reason)
        assert store.confirmations() == []
        (rejection,) = store.confirmation_rejections()
        assert (rejection.reason, rejection.trial_ref) == (reason, FRANKA.trial_ref)


@pytest.mark.parametrize(
    ('changes', 'reason'),
    [
        ({'trial_ref': 'trial-' + '0' * 24}, 'unknown_trial'),
        ({'experience_id': ROBOTIQ.experience_id}, 'unknown_trial'),  # another trial's id
        ({'experience_id': 'exp-' + '0' * 32}, 'unknown_trial'),
        (
            {
                'observed_at': FRANKA.recorded_at - 10.0,
                'received_at': FRANKA.recorded_at - 5.0,
            },
            'observed_before_trial',
        ),
        ({'received_at': NOW + 10 * 86400.0}, 'arrives_in_future'),
    ],
)
def test_invalid_confirmations_are_refused_and_recorded(
    path: Path, changes: dict[str, Any], reason: str
) -> None:
    with _store(path) as store:
        receipt = store.submit_confirmation(synthetic_confirmation(FRANKA, **changes))
        assert (receipt.status, receipt.reason) == (REJECTED, reason)
        assert store.confirmations() == []
        assert [r.reason for r in store.confirmation_rejections()] == [reason]


@pytest.mark.parametrize(
    'payload',
    [
        {'schema': 'outcome-confirmation/1'},
        {'trial_ref': 'trial-abc', 'evaluator_label': 'success'},
        'success',
    ],
)
def test_malformed_payloads_are_refused_and_recorded(path: Path, payload: object) -> None:
    with _store(path) as store:
        receipt = store.submit_confirmation(payload)  # type: ignore[arg-type]
        assert (receipt.status, receipt.reason, receipt.confirmation_id) == (
            REJECTED,
            'malformed',
            None,
        )
        (rejection,) = store.confirmation_rejections()
        assert rejection.reason == 'malformed' and rejection.payload


def test_a_confirmation_with_ambiguous_causality_is_stored_as_stated(path: Path) -> None:
    with _store(path) as store:
        confirmation = synthetic_confirmation(
            FRANKA, ConfirmedOutcome.FAILURE, grasp_causality=GraspCausality.AMBIGUOUS
        )
        assert store.submit_confirmation(confirmation).status is STORED
        assert store.confirmations()[0].confirmation.grasp_causality is GraspCausality.AMBIGUOUS


# -- atomicity and integrity --------------------------------------------------------


def test_an_interrupted_submission_stores_nothing(path: Path) -> None:
    def fault(point: str) -> None:
        if point == 'confirm:after-insert':
            raise RuntimeError('interrupted')

    with _store(path, fault=fault) as store:
        with pytest.raises(RuntimeError, match='interrupted'):
            store.submit_confirmation(synthetic_confirmation(FRANKA))
        assert store.confirmations() == []
        assert store.confirmation_rejections() == []
    with _store(path) as store:  # and a later submission works
        assert store.submit_confirmation(synthetic_confirmation(FRANKA)).status is STORED


def test_a_tampered_confirmation_is_detected(path: Path) -> None:
    with _store(path) as store:
        store.submit_confirmation(synthetic_confirmation(FRANKA))
    with sqlite3.connect(path) as raw:
        raw.execute('DROP TRIGGER confirmations_no_update')
        raw.execute("UPDATE confirmations SET payload = replace(payload, 'success', 'failure')")
    with (
        SqliteExperienceStore(path, confirmation_policy=POLICY) as store,
        pytest.raises(IntegrityError, match='hash'),
    ):
        store.confirmations()


def test_confirmations_are_read_as_of_their_storage_time(path: Path) -> None:
    with _store(path) as store:
        first = synthetic_confirmation(FRANKA, delay_s=60.0)
        second = synthetic_confirmation(ROBOTIQ, delay_s=60.0)
        store.submit_confirmation(first)
        between = store.confirmations()[0].stored_at
        store.submit_confirmation(second)
        assert [s.confirmation for s in store.confirmations(stored_by=between)] == [first]
        assert len(store.confirmations()) == 2
    assert _rows(path, 'SELECT COUNT(*) FROM confirmations') == [(2,)]

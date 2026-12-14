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
Confirmation mechanism end to end (05A C09).

Delayed, duplicate, conflicting and invalid confirmations; atomic and
concurrent amendments; the audit history across reopening; the exclusion
of unresolved evidence; evaluator labels never becoming confirmations.

Experiences come from real application trial records, recorded through
the application's ExperienceRecorder. Every confirmation is a SYNTHETIC
fixture (confirmation_fixtures): ``synthetic=True`` and a note saying so.
"""

from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import threading

from confirmation_fixtures import synthetic_confirmation, SYNTHETIC_NOTE
from experience_fixtures import adaptive_record, SIMULATION
from grasping_control.memory.confirmation import (
    Confirmation,
    ConfirmationKind,
    ConfirmationPolicy,
    ConfirmedOutcome,
    GraspCausality,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by, history_as_of
from grasping_control.memory.outcome import EvidenceClass
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import ConfirmationStatus, SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
import pytest

REPOSITORY = Path(__file__).resolve().parents[4]
EVALUATION = REPOSITORY / 'results/experience_memory/recording_run/adaptive/evaluation_v2.jsonl'
PACKAGE = Path(__file__).resolve().parents[1] / 'grasping_control'
POLICY = ConfirmationPolicy(
    operators=frozenset({'operator:test_station', 'operator:second_station'}),
    tasks=frozenset({'task:place_monitor'}),
    accept_synthetic=True,  # test policy: synthetic fixtures only
)
DAY = 86400.0


class Clock:
    """A settable wall clock for the store."""

    def __init__(self, now: float) -> None:
        """Start at ``now``."""
        self.now = now

    def __call__(self) -> float:
        """Return the current time."""
        return self.now


def _recorded(path: Path, clock: Clock) -> list[Experience]:
    """Record three real trials through the application's recorder."""
    records = [adaptive_record('franka_hand', repetition=r) for r in range(2)]
    records.append(adaptive_record('robotiq_2f85'))
    with SqliteExperienceStore(path, clock=clock) as store:
        recorder = ExperienceRecorder(store, SIMULATION)
        for record in records:
            assert recorder.record(record).status == 'inserted'
        return list(store.find(ExperienceFilter()))


@pytest.fixture
def setup(tmp_path: Path) -> tuple[Path, Clock, list[Experience]]:
    path = tmp_path / 'experiences.db'
    first = convert(adaptive_record('franka_hand'), SIMULATION)
    clock = Clock(finished_by(first) + 60.0)
    found = _recorded(path, clock)
    clock.now = max(finished_by(e) for e in found) + DAY  # confirmations arrive before now
    return path, clock, found


def _open(path: Path, clock: Clock) -> SqliteExperienceStore:
    return SqliteExperienceStore(path, clock=clock, confirmation_policy=POLICY)


# -- delayed ------------------------------------------------------------------------


def test_a_confirmation_days_later_survives_reopening(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    trial = experiences[0]
    clock.now = finished_by(trial) + 3 * DAY
    confirmation = synthetic_confirmation(trial, delay_s=3 * DAY - 60.0)
    with _open(path, clock) as store:
        assert store.submit_confirmation(confirmation).status is ConfirmationStatus.STORED
    with _open(path, clock) as store:  # a later session
        assert [s.confirmation for s in store.confirmations(trial.trial_ref)] == [confirmation]
        assert store.get(trial.experience_id) == trial
        before = history_as_of(store, finished_by(trial) + DAY)
        after = history_as_of(store, clock.now)
    resolved = {t.experience.trial_ref: t.resolution for t in before.trials}
    assert resolved[trial.trial_ref].evidence_class is EvidenceClass.NONE
    resolved = {t.experience.trial_ref: t.resolution for t in after.trials}
    assert resolved[trial.trial_ref].evidence_class is EvidenceClass.CONFIRMED_SUCCESS


# -- duplicate, conflicting, invalid -----------------------------------------------


def test_the_audit_history_is_complete_and_ordered(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    trial = experiences[0]
    first = synthetic_confirmation(trial, delay_s=60.0)
    contradiction = synthetic_confirmation(trial, ConfirmedOutcome.FAILURE, delay_s=90.0)
    amendment = replace(contradiction, amends=first.confirmation_id)
    other_source = synthetic_confirmation(
        trial, delay_s=120.0, source_id='operator:second_station'
    )
    submissions: list[tuple[Confirmation | dict[str, object], ConfirmationStatus]] = [
        (first, ConfirmationStatus.STORED),
        (first, ConfirmationStatus.ALREADY_STORED),
        (contradiction, ConfirmationStatus.REJECTED),
        (amendment, ConfirmationStatus.STORED),
        (other_source, ConfirmationStatus.STORED),
        (
            {'schema': 'outcome-confirmation/1', 'trial_ref': trial.trial_ref},
            ConfirmationStatus.REJECTED,
        ),
    ]
    with _open(path, clock) as store:
        for submission, expected in submissions:
            clock.now += 1.0
            assert store.submit_confirmation(submission).status is expected
    with _open(path, clock) as store:
        stored = store.confirmations(trial.trial_ref)
        rejections = store.confirmation_rejections()
    assert [s.confirmation for s in stored] == [first, amendment, other_source]
    assert [s.stored_at for s in stored] == sorted(s.stored_at for s in stored)
    assert [r.reason for r in rejections] == ['contradicts_without_amendment', 'malformed']
    assert all(r.trial_ref == trial.trial_ref for r in rejections)
    # Every submission is accounted for: stored, recognised as stored, or refused.
    assert len(stored) + 1 + len(rejections) == len(submissions)


def test_unresolved_evidence_is_excluded_from_recommendation(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    conflicted, ambiguous, indirect = experiences
    with _open(path, clock) as store:
        store.submit_confirmation(synthetic_confirmation(conflicted))
        store.submit_confirmation(
            synthetic_confirmation(
                conflicted, ConfirmedOutcome.FAILURE, source_id='operator:second_station'
            )
        )
        store.submit_confirmation(
            synthetic_confirmation(
                ambiguous,
                ConfirmedOutcome.FAILURE,
                kind=ConfirmationKind.TASK_LEVEL,
                source_id='task:place_monitor',
                grasp_causality=GraspCausality.AMBIGUOUS,
            )
        )
        store.submit_confirmation(
            synthetic_confirmation(indirect, reliability=Reliability.INDIRECT)
        )
        snapshot = history_as_of(store, clock.now)
    classes = {t.experience.trial_ref: t.resolution for t in snapshot.trials}
    assert classes[conflicted.trial_ref].evidence_class is EvidenceClass.UNRESOLVED_CONFLICT
    assert classes[ambiguous.trial_ref].evidence_class is EvidenceClass.NONE
    assert classes[indirect.trial_ref].evidence_class is EvidenceClass.INDIRECT_POSITIVE
    assert not any(r.admissible for r in classes.values())


# -- atomic and concurrent amendments ------------------------------------------------


def test_an_interrupted_amendment_leaves_the_original_standing(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    trial = experiences[0]
    first = synthetic_confirmation(trial, delay_s=60.0)
    with _open(path, clock) as store:
        store.submit_confirmation(first)

    def fault(point: str) -> None:
        if point == 'confirm:after-insert':
            raise RuntimeError('interrupted')

    amendment = synthetic_confirmation(
        trial, ConfirmedOutcome.FAILURE, delay_s=90.0, amends=first.confirmation_id
    )
    with (
        SqliteExperienceStore(path, fault, clock, POLICY) as store,
        pytest.raises(RuntimeError, match='interrupted'),
    ):
        store.submit_confirmation(amendment)
    with _open(path, clock) as store:
        assert [s.confirmation for s in store.confirmations()] == [first]
        resolved = {
            t.experience.trial_ref: t.resolution for t in history_as_of(store, clock.now).trials
        }
        assert resolved[trial.trial_ref].evidence_class is EvidenceClass.CONFIRMED_SUCCESS
        assert store.submit_confirmation(amendment).status is ConfirmationStatus.STORED


def test_concurrent_amendments_of_one_confirmation_store_exactly_one(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    trial = experiences[0]
    first = synthetic_confirmation(trial, delay_s=60.0)
    with _open(path, clock) as store:
        store.submit_confirmation(first)
    amendments = [
        synthetic_confirmation(
            trial, ConfirmedOutcome.FAILURE, delay_s=60.0 + n, amends=first.confirmation_id
        )
        for n in range(1, 7)
    ]
    stores = [_open(path, clock) for _ in amendments]
    statuses: list[ConfirmationStatus] = []
    errors: list[BaseException] = []
    barrier = threading.Barrier(len(amendments))

    def submit(store: SqliteExperienceStore, amendment: Confirmation) -> None:
        try:
            barrier.wait()
            statuses.append(store.submit_confirmation(amendment).status)
        except BaseException as error:
            errors.append(error)

    threads = [
        threading.Thread(target=submit, args=pair) for pair in zip(stores, amendments, strict=True)
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    for store in stores:
        store.close()
    assert errors == []
    assert statuses.count(ConfirmationStatus.STORED) == 1
    assert statuses.count(ConfirmationStatus.REJECTED) == len(amendments) - 1
    with _open(path, clock) as store:
        assert len(store.confirmations()) == 2
        assert {r.reason for r in store.confirmation_rejections()} == {'invalid_amendment'}


# -- synthetic fixtures and evaluator labels ---------------------------------------


def test_fixture_confirmations_are_always_labelled_synthetic(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    _, _, experiences = setup
    for experience in experiences:
        for outcome in ConfirmedOutcome:
            confirmation = synthetic_confirmation(experience, outcome)
            assert confirmation.synthetic and SYNTHETIC_NOTE in confirmation.note


def test_a_production_policy_refuses_synthetic_fixtures(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    production = replace(POLICY, accept_synthetic=False)
    with SqliteExperienceStore(path, clock=clock, confirmation_policy=production) as store:
        receipt = store.submit_confirmation(synthetic_confirmation(experiences[0]))
        assert (receipt.status, receipt.reason) == (ConfirmationStatus.REJECTED, 'unauthorised')
        assert store.confirmations() == []


def test_evaluator_labels_cannot_become_confirmations(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    trial = experiences[0]
    evaluation = json.loads(EVALUATION.read_text(encoding='utf-8').splitlines()[0])
    label = 'success' if evaluation['classification'] == 'retained' else 'failure'
    relabelled = synthetic_confirmation(trial).to_dict()
    relabelled.update(
        source_id='evaluator:retention_v2',
        outcome=label,
        note=f'evaluator classification {evaluation["classification"]}',
        synthetic=False,
    )
    disguised = dict(relabelled, source_id='operator:evaluator_bridge')
    with _open(path, clock) as store:
        refused = store.submit_confirmation(relabelled)
        assert (refused.status, refused.reason) == (ConfirmationStatus.REJECTED, 'malformed')
        hidden = store.submit_confirmation(disguised)  # not an authorised source either
        assert (hidden.status, hidden.reason) == (ConfirmationStatus.REJECTED, 'unauthorised')
        assert store.confirmations() == []


def test_no_application_module_reads_evaluator_outputs() -> None:
    names = ('evaluation_v2', 'load.jsonl', 'evaluation.jsonl', 'evaluator_label')
    offenders = [
        str(path.relative_to(PACKAGE))
        for path in PACKAGE.rglob('*.py')
        for name in names
        if name in path.read_text(encoding='utf-8')
        and 'never read' not in path.read_text(encoding='utf-8')
    ]
    assert offenders == []


def test_confirmations_never_change_stored_experiences(
    setup: tuple[Path, Clock, list[Experience]],
) -> None:
    path, clock, experiences = setup
    with sqlite3.connect(path) as raw:
        before = raw.execute('SELECT experience_id, payload FROM experiences').fetchall()
    with _open(path, clock) as store:
        for experience in experiences:
            store.submit_confirmation(synthetic_confirmation(experience))
    with sqlite3.connect(path) as raw:
        assert raw.execute('SELECT experience_id, payload FROM experiences').fetchall() == before

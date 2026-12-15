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

"""Offline supervisory labels: the record kind and its storage (05E C03)."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import sqlite3

from grasping_control.memory.evidence import OutcomeLabel
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import InsertStatus, StoreError
from grasping_control.memory.supervision import (
    FAILURE_CLASSES,
    SupervisionError,
    SupervisoryLabel,
)
from memory_fixtures import supervisory, trial
import pytest


@pytest.mark.parametrize(
    ('classification', 'outcome'),
    [('retained', OutcomeLabel.SUCCESS)] + [(c, OutcomeLabel.FAILURE) for c in FAILURE_CLASSES],
)
def test_valid_evaluations_give_a_label(classification: str, outcome: OutcomeLabel) -> None:
    label = supervisory(trial(1), classification)
    assert label.supervisory_outcome is outcome and label.usable
    assert label.application_outcome == 'unknown'  # the application's own, unchanged
    assert not label.hardware_observation and label.label_source == 'offline-mujoco-evaluator'


@pytest.mark.parametrize('classification', ['invalid_evaluation', 'invalid_placement'])
def test_invalid_evaluations_are_never_labels(classification: str) -> None:
    label = supervisory(trial(1), classification)
    assert label.supervisory_outcome is None and not label.usable
    assert label.invalid_reason.startswith('invalid evaluation')


def test_a_label_cannot_claim_to_be_a_hardware_observation() -> None:
    with pytest.raises(SupervisionError, match='hardware observation'):
        replace(supervisory(trial(1)), hardware_observation=True)


def test_a_label_cannot_contradict_its_classification() -> None:
    label = supervisory(trial(1), 'lost_during_load')
    with pytest.raises(SupervisionError, match='does not follow'):
        replace(label, supervisory_outcome=OutcomeLabel.SUCCESS)
    with pytest.raises(SupervisionError, match='does not follow'):
        replace(
            supervisory(trial(1), 'invalid_evaluation'), supervisory_outcome=OutcomeLabel.FAILURE
        )
    with pytest.raises(SupervisionError, match='does not follow'):
        replace(label, reference_classification='something_else')


def test_only_criterion_v2_labels_and_no_measurements() -> None:
    label = supervisory(trial(1))
    with pytest.raises(SupervisionError, match='criterion v2'):
        replace(label, criterion_version='evaluator-retention/1')
    with pytest.raises(SupervisionError, match='provenance may not carry'):
        replace(label, provenance={'load_displacement_m': '0.01'})
    with pytest.raises(SupervisionError, match='label source'):
        replace(label, label_source='retention_sensor')


def test_the_record_round_trips_with_a_content_id() -> None:
    label = supervisory(trial(1), 'excessive_displacement')
    record = label.to_dict()
    assert SupervisoryLabel.from_dict(record) == label
    assert str(record['label_id']).startswith('sup-')
    with pytest.raises(SupervisionError, match='label_id'):
        SupervisoryLabel.from_dict({**record, 'label_id': 'sup-' + '0' * 32})


def test_the_store_keeps_one_append_only_label_per_experience(tmp_path: Path) -> None:
    experience = trial(1)
    with SqliteExperienceStore(tmp_path / 'memory.db') as store:
        store.insert(experience)
        label = supervisory(experience)
        assert store.submit_supervisory_label(label) is InsertStatus.INSERTED
        assert store.submit_supervisory_label(label) is InsertStatus.ALREADY_STORED
        with pytest.raises(SupervisionError, match='never replaced'):
            store.submit_supervisory_label(supervisory(experience, 'lost_during_load'))
        with pytest.raises(SupervisionError, match='not a stored experience'):
            store.submit_supervisory_label(supervisory(trial(2)))
        with pytest.raises(SupervisionError, match='another trial reference'):
            store.submit_supervisory_label(
                replace(supervisory(experience), trial_ref='trial-' + 'f' * 24)
            )
        stored = store.supervisory_labels()
        assert [s.label for s in stored] == [label]
        # The experience's own outcome is untouched.
        kept = store.get(experience.experience_id)
        assert kept is not None and kept.outcome.label is OutcomeLabel.UNKNOWN
    raw = sqlite3.connect(tmp_path / 'memory.db')
    with pytest.raises(sqlite3.DatabaseError, match='append-only'):
        raw.execute("UPDATE supervisory_labels SET supervisory_outcome = 'failure'")
    with pytest.raises(sqlite3.DatabaseError, match='append-only'):
        raw.execute('DELETE FROM supervisory_labels')
    raw.close()


def test_a_tampered_label_is_detected(tmp_path: Path) -> None:
    experience = trial(1)
    with SqliteExperienceStore(tmp_path / 'memory.db') as store:
        store.insert(experience)
        store.submit_supervisory_label(supervisory(experience))
    raw = sqlite3.connect(tmp_path / 'memory.db')
    raw.execute('DROP TRIGGER supervisory_labels_no_update')
    raw.execute("UPDATE supervisory_labels SET payload = replace(payload, 'retained', 'x')")
    raw.commit()
    raw.close()
    with SqliteExperienceStore(tmp_path / 'memory.db') as store, pytest.raises(StoreError):
        store.supervisory_labels()


def test_as_of_reading_excludes_later_labels(tmp_path: Path) -> None:
    now = [100.0]
    with SqliteExperienceStore(tmp_path / 'memory.db', clock=lambda: now[0]) as store:
        first, second = trial(1), trial(2)
        store.insert(first)
        store.insert(second)
        store.submit_supervisory_label(supervisory(first))
        now[0] = 200.0
        store.submit_supervisory_label(supervisory(second))
        assert [s.label.experience_id for s in store.supervisory_labels(stored_by=150.0)] == [
            first.experience_id
        ]

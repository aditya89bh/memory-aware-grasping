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
The memory decision audit trail and recording after the trial (05A C20).

Trials run on the kinematic test gripper through the real session and
gateway; the stores hold fixture trials with SYNTHETIC confirmations
accepted only by the test policy (memory_fixtures). Nothing here is
evidence that a recommended parameter works.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
import json
from pathlib import Path
import sqlite3

from grasping_control.application.memory_aware import (
    BASELINE,
    MEMORY,
    MemoryAwareController,
    MemoryAwareTrial,
)
from grasping_control.application.recording import trial_record
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.confirmation import Confirmation
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import history_as_of
from grasping_control.memory.outcome import EvidenceClass
from grasping_control.memory.recording import decision_ref_of, ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import IntegrityError, StoreError
from memory_fixtures import confirmed, decision_time, FROZEN, SELECTION, SUCCESS, trial
import pytest
from test_adaptive_controller import rig
from test_memory_aware_controller import _task
from test_memory_recommendation import _store


def _successes(effort: float = 22.0) -> list[tuple[Experience, tuple[Confirmation, ...]]]:
    return [(t, confirmed(t, SUCCESS)) for t in (trial(n, effort=effort) for n in (1, 2, 3))]


def _advisor(store: SqliteExperienceStore, log: bool = True) -> MemoryAdvisor:
    return MemoryAdvisor(
        store,
        SELECTION,
        FROZEN,
        'franka_hand',
        'trajectory',
        clock=decision_time,
        log=store if log else None,
    )


def _trial(store: SqliteExperienceStore, log: bool = True) -> MemoryAwareTrial:
    controller = MemoryAwareController(
        rig('franka_hand').controller.with_config(FROZEN), _advisor(store, log)
    )
    return controller.run(_task())


def test_every_decision_is_recorded_before_it_is_used(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes())
    advice = _advisor(store).advise(_task())
    (stored,) = store.decisions()
    assert stored.decision_ref == advice.decision_ref and stored.source == MEMORY
    assert stored.trial_id == 'trial-present' and stored.execution is None
    assert stored.record == json.loads(json.dumps(advice.record()))  # as stored, in JSON


def test_the_record_holds_the_whole_decision(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes())
    record = _advisor(store).advise(_task()).record()
    assert {
        'advisor',
        'trial_id',
        'decision_ref',
        'source',
        'experience_id',
        'parameters',
        'baseline',
        'reasons',
        'config',
        'query',
        'retrieval',
        'eligibility',
        'selection',
        'negative_evidence',
        'constraints',
    } <= set(record)
    retrieval = record['retrieval']
    assert isinstance(retrieval, Mapping)
    (first, *_) = retrieval['retrieved']
    assert {'experience_id', 'score', 'coverage', 'evidence', 'compatibility'} <= set(first)
    assert first['evidence']['class'] == 'confirmed_success'  # the reliability
    assert record['config'] == SELECTION.identity()
    assert record['config']['status'] == 'provisionally_frozen'
    selection = record['selection']
    assert isinstance(selection, Mapping) and selection['candidates']


def test_a_fallback_decision_is_recorded_with_its_reasons(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    advice = _advisor(store).advise(_task())
    (stored,) = store.decisions()
    assert stored.source == BASELINE and advice.parameters is None
    assert 'insufficient evidence' in stored.record['reasons'][0]  # type: ignore[index]


def test_a_decision_that_cannot_be_recorded_is_not_used(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes())
    with sqlite3.connect(tmp_path / 'm.db') as connection:
        connection.execute('DROP TABLE decision_executions')
        connection.execute('DROP TABLE memory_decisions')
    result = _trial(store)
    assert result.source == BASELINE
    assert str(result.advice.record()['fallback']).startswith('advisor failed: StoreError')


def test_the_same_decision_again_changes_nothing(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    record = _advisor(store, log=False).advise(_task()).record()
    assert store.record_decision(record) is True
    assert store.record_decision(record) is False
    with pytest.raises(IntegrityError, match='other content'):
        store.record_decision({**record, 'reasons': ['edited']})
    with pytest.raises(StoreError, match='malformed'):
        store.record_decision({'decision_ref': 'mdec-x'})
    with pytest.raises(StoreError, match='mdec-'):
        store.record_decision({**record, 'decision_ref': 'other'})


def test_decisions_are_append_only(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    _advisor(store).advise(_task())
    with sqlite3.connect(tmp_path / 'm.db') as connection:
        for statement in (
            "UPDATE memory_decisions SET source = 'memory'",
            'DELETE FROM memory_decisions',
        ):
            with pytest.raises(sqlite3.IntegrityError, match='append-only'):
                connection.execute(statement)


def test_a_tampered_decision_is_detected(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    _advisor(store).advise(_task())
    with sqlite3.connect(tmp_path / 'm.db') as connection:
        connection.execute('DROP TRIGGER memory_decisions_no_update')
        connection.execute("UPDATE memory_decisions SET payload = '{}'")
    with pytest.raises(IntegrityError, match='does not match its hash'):
        store.decisions()


def test_a_memory_trial_is_recorded_and_linked_after_it_ran(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes())
    result = _trial(store)
    assert result.source == MEMORY
    record = trial_record(result)
    reference = decision_ref_of(record)
    assert reference == result.advice.decision_ref
    report = ExperienceRecorder(store).record(record)
    assert report.status == 'inserted' and report.decision_linked
    assert report.decision_ref == reference
    experience = store.get(report.experience_id)
    assert experience is not None
    assert experience.execution.policy == 'memory_aware'
    assert experience.parameter_selection.source == MEMORY
    assert experience.parameter_selection.decision_ref == reference
    assert experience.initial_parameters.effort == 22.0
    (stored,) = store.decisions()
    assert stored.execution == {
        'experience_id': experience.experience_id,
        'trial_ref': experience.trial_ref,
        'parameter_source': MEMORY,
        'outcome_label': experience.outcome.label.value,
        'linked_at': stored.execution['linked_at'],  # type: ignore[index]
    }


def test_a_fallback_trial_is_recorded_as_the_frozen_baseline(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    result = _trial(store)
    report = ExperienceRecorder(store).record(trial_record(result))
    assert report.decision_linked
    experience = store.get(report.experience_id)
    assert experience is not None and experience.execution.policy == 'memory_aware'
    assert experience.parameter_selection.source == BASELINE
    assert experience.parameter_selection.decision_ref is None
    (stored,) = store.decisions()
    assert stored.execution is not None and stored.execution['parameter_source'] == BASELINE


def test_a_recorded_trial_is_unknown_until_confirmed(tmp_path: Path) -> None:
    # The application's own outcome label never becomes evidence by itself.
    store = _store(tmp_path / 'm.db', _successes())
    report = ExperienceRecorder(store).record(trial_record(_trial(store)))
    snapshot = history_as_of(store, 4.0e9)
    present = next(
        t for t in snapshot.trials if t.experience.experience_id == report.experience_id
    )
    assert present.resolution.evidence_class is not EvidenceClass.CONFIRMED_SUCCESS
    assert not present.resolution.admissible


def test_a_link_must_match_the_decision(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', _successes())
    first = _trial(store)
    report = ExperienceRecorder(store).record(trial_record(first))
    experience = store.get(report.experience_id)
    assert experience is not None
    other = _advisor(store).advise(replace(_task(), trial_id='trial-other'))
    with pytest.raises(IntegrityError, match='another decision'):
        store.link_execution(other.decision_ref, experience)
    with pytest.raises(StoreError, match='unknown decision'):
        store.link_execution('mdec-' + 'f' * 32, experience)
    assert store.link_execution(report.decision_ref, experience) is False  # already linked


def test_a_trial_without_memory_names_no_decision(tmp_path: Path) -> None:
    store = _store(tmp_path / 'm.db', [])
    controller = MemoryAwareController(rig('franka_hand').controller.with_config(FROZEN))
    record = trial_record(controller.run(_task()))
    assert decision_ref_of(record) == ''
    report = ExperienceRecorder(store).record(record)
    assert report.status == 'inserted' and not report.decision_linked and not report.reason

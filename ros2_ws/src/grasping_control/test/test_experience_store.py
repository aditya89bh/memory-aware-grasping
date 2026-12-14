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

"""SQLite experience store: persistence, integrity, migrations, filters (04C C28-C33)."""

from __future__ import annotations

from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sqlite3
import subprocess
import sys
import threading
from typing import Any

from experience_fixtures import (
    adaptive_experience,
    conventional_record,
    historical_payloads,
    SIMULATION,
)
from grasping_control.memory.context import ContextSource, ContextValue, environment_context
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import (
    canonical_json,
    Experience,
    IncompatibleSchemaError,
    upgrade_v1,
)
from grasping_control.memory.sqlite_store import (
    _create_v1,
    DB_SCHEMA_VERSION,
    SqliteExperienceStore,
)
from grasping_control.memory.store import (
    DuplicateExperienceError,
    ExperienceFilter,
    ExperienceStore,
    InsertStatus,
    IntegrityError,
    StoreError,
)
import pytest

ALL = ExperienceFilter()
FRANKA = adaptive_experience('franka_hand')
ROBOTIQ = adaptive_experience('robotiq_2f85', 'small')
CONVENTIONAL = convert(conventional_record(), SIMULATION)


def variant(base: Experience, number: int, **changes: object) -> Experience:
    """Return a distinct experience (own id and trial reference)."""
    return replace(
        base,
        experience_id=f'exp-{number:032x}',
        trial_ref=f'trial-{number:024x}',
        **changes,  # type: ignore[arg-type]
    )


@pytest.fixture
def path(tmp_path: Path) -> Path:
    return tmp_path / 'experiences.db'


def test_the_store_is_an_experience_store_in_wal_mode(path: Path) -> None:
    store: ExperienceStore = SqliteExperienceStore(path)
    store.close()
    with sqlite3.connect(path) as raw:
        assert raw.execute('PRAGMA journal_mode').fetchone()[0] == 'wal'
        indexes = {r[0] for r in raw.execute("SELECT name FROM sqlite_master WHERE type='index'")}
    assert {'experiences_gripper', 'experiences_category', 'dimensions_name'} <= indexes


def test_insert_get_count_and_explicit_delete(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        assert store.insert(FRANKA) is InsertStatus.INSERTED
        assert store.get(FRANKA.experience_id) == FRANKA
        assert store.get('exp-missing') is None
        assert store.count(ALL) == 1
        with pytest.raises(ValueError, match='reason'):
            store.delete(FRANKA.experience_id, ' ')
        assert store.delete(FRANKA.experience_id, 'recorded with a wrong calibration')
        assert not store.delete(FRANKA.experience_id, 'again')
        assert store.count(ALL) == 0
        [deletion] = store.deletions()
        assert deletion.reason == 'recorded with a wrong calibration'


def test_experiences_survive_a_restart(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        for experience in (FRANKA, ROBOTIQ, CONVENTIONAL):
            store.insert(experience)
    with SqliteExperienceStore(path) as store:
        assert store.count(ALL) == 3
        assert store.find(ALL) == sorted(
            [FRANKA, ROBOTIQ, CONVENTIONAL], key=lambda e: (e.recorded_at, e.experience_id)
        )


def test_duplicates_are_prevented(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(FRANKA)
        assert store.insert(FRANKA) is InsertStatus.ALREADY_STORED
        with pytest.raises(DuplicateExperienceError):  # same id, other content
            longer = replace(FRANKA.execution, duration_s=FRANKA.execution.duration_s + 1.0)
            store.insert(replace(FRANKA, execution=longer))
        with pytest.raises(DuplicateExperienceError):  # same trial, other id
            store.insert(replace(FRANKA, experience_id='exp-' + 'f' * 32))
        assert store.count(ALL) == 1


@pytest.mark.parametrize('point', ['insert:after-experience', 'insert:before-commit'])
def test_a_failed_insert_leaves_nothing(path: Path, point: str) -> None:
    def fault(at: str) -> None:
        if at == point:
            raise RuntimeError('interrupted')

    with SqliteExperienceStore(path, fault=fault) as store:
        with pytest.raises(RuntimeError, match='interrupted'):
            store.insert(FRANKA)
        assert store.count(ALL) == 0
    with sqlite3.connect(path) as raw:
        assert raw.execute('SELECT COUNT(*) FROM experience_dimensions').fetchone()[0] == 0
        assert raw.execute('SELECT COUNT(*) FROM experience_evidence').fetchone()[0] == 0
    with SqliteExperienceStore(path) as store:  # and the store still works
        assert store.insert(FRANKA) is InsertStatus.INSERTED


def test_a_failed_delete_keeps_the_experience(path: Path) -> None:
    def fault(at: str) -> None:
        if at == 'delete:after-delete':
            raise RuntimeError('interrupted')

    with SqliteExperienceStore(path, fault=fault) as store:
        store.insert(FRANKA)
        with pytest.raises(RuntimeError):
            store.delete(FRANKA.experience_id, 'test')
        assert store.get(FRANKA.experience_id) == FRANKA
        assert store.deletions() == []


def test_a_process_killed_mid_write_leaves_a_consistent_store(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(ROBOTIQ)
    payload = json.dumps(FRANKA.to_dict())
    script = (
        'import json, os, sys\n'
        'from grasping_control.memory.experience import experience_from_dict\n'
        'from grasping_control.memory.sqlite_store import SqliteExperienceStore\n'
        'def fault(at):\n'
        "    if at == 'insert:after-experience':\n"
        '        os._exit(3)  # no rollback, no close: the process dies\n'
        'store = SqliteExperienceStore(sys.argv[1], fault=fault)\n'
        'store.insert(experience_from_dict(json.loads(sys.stdin.read())))\n'
    )
    done = subprocess.run(
        [sys.executable, '-c', script, str(path)], input=payload, text=True, check=False
    )
    assert done.returncode == 3
    with SqliteExperienceStore(path) as store:  # integrity check on open
        assert store.find(ALL) == [ROBOTIQ]
        assert store.insert(FRANKA) is InsertStatus.INSERTED


def test_a_tampered_payload_is_detected(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(FRANKA)
    with sqlite3.connect(path) as raw:
        raw.execute("UPDATE experiences SET payload = replace(payload, 'unknown', 'success')")
    with SqliteExperienceStore(path) as store:
        with pytest.raises(IntegrityError, match='hash'):
            store.get(FRANKA.experience_id)
        with pytest.raises(IntegrityError):
            store.find(ALL)


def test_a_stored_row_of_another_schema_is_incompatible(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(FRANKA)
    with sqlite3.connect(path) as raw:
        raw.execute("UPDATE experiences SET schema_version = 'grasp-experience/9'")
    with SqliteExperienceStore(path) as store:
        with pytest.raises(IncompatibleSchemaError):
            store.get(FRANKA.experience_id)
        assert store.count(ALL) == 0  # the default filter selects the compatible schema


def test_database_errors_become_store_errors(path: Path) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(FRANKA)
    with sqlite3.connect(path) as raw:
        raw.execute('DROP TABLE experience_evidence')
    with SqliteExperienceStore(path) as store:
        with pytest.raises(StoreError, match='nothing was changed'):
            store.insert(ROBOTIQ)
        assert store.count(ALL) == 1


def test_a_file_that_is_not_a_database_is_refused(tmp_path: Path) -> None:
    junk = tmp_path / 'junk.db'
    junk.write_bytes(b'not a database' * 100)
    with pytest.raises(StoreError):
        SqliteExperienceStore(junk)


# -- C30 versioning and migrations --------------------------------------------------


def _v1_database(path: Path, payload: dict[str, Any]) -> None:
    """Write a database schema 1 store holding one grasp-experience/1 payload."""
    text = canonical_json(payload)
    raw = sqlite3.connect(path, isolation_level=None)
    raw.execute('BEGIN')
    _create_v1(raw)
    raw.execute(
        'INSERT INTO experiences VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
        (
            payload['experience_id'],
            payload['trial_ref'],
            hashlib.sha256(text.encode('utf-8')).hexdigest(),
            payload['schema_version'],
            payload['recorded_at'],
            payload['hardware']['gripper_id'],
            payload['hardware']['backend_id'],
            'config',
            'medium',
            'simulation',
            'unknown',
            'indirect',
            1,
            payload['provenance']['software_commit'],
            text,
            0.0,
        ),
    )
    raw.execute('COMMIT')
    raw.close()


def test_a_version_1_store_is_migrated_with_its_data(path: Path) -> None:
    payload = historical_payloads()[0]
    _v1_database(path, payload)
    with SqliteExperienceStore(path) as store:
        assert store.db_schema_version == DB_SCHEMA_VERSION == 4
        experience = store.get(payload['experience_id'])
        assert experience is not None
        assert experience.to_dict() == upgrade_v1(payload)
        found = store.find(ExperienceFilter(required_dimensions=('contact_aperture_m',)))
        assert found == [experience]  # the migrations indexed the stored dimensions
        assert store.count(ExperienceFilter(evidence_type='aperture_series')) == 1


@pytest.mark.parametrize(
    ('key', 'value', 'message'),
    [
        ('db_schema_version', '5', 'reads up to'),
        ('application', 'something_else', 'belongs to'),
        ('experience_schema', 'grasp-experience/1', 'stores'),
        ('experience_schema', 'grasp-experience/3', 'stores'),
    ],
)
def test_incompatible_stores_are_refused_and_left_unchanged(
    path: Path, key: str, value: str, message: str
) -> None:
    with SqliteExperienceStore(path) as store:
        store.insert(FRANKA)
    with sqlite3.connect(path) as raw:
        raw.execute('UPDATE meta SET value = ? WHERE key = ?', (value, key))
    before = path.read_bytes()
    with pytest.raises(IncompatibleSchemaError, match=message):
        SqliteExperienceStore(path)
    with sqlite3.connect(path) as raw:
        assert raw.execute('SELECT value FROM meta WHERE key = ?', (key,)).fetchone()[0] == value
    assert len(path.read_bytes()) == len(before)


def test_a_foreign_database_is_refused(path: Path) -> None:
    with sqlite3.connect(path) as raw:
        raw.execute('CREATE TABLE other (x INTEGER)')
    with pytest.raises(IncompatibleSchemaError, match='not an experience store'):
        SqliteExperienceStore(path)


# -- concurrency ---------------------------------------------------------------------


def test_concurrent_writers_on_two_connections(path: Path) -> None:
    stores = [SqliteExperienceStore(path), SqliteExperienceStore(path)]
    errors: list[BaseException] = []
    statuses: list[InsertStatus] = []

    def write(store: SqliteExperienceStore, offset: int) -> None:
        try:
            for n in range(20):
                store.insert(variant(FRANKA, offset + n))
            statuses.append(store.insert(ROBOTIQ))  # both try the same experience
        except BaseException as error:
            errors.append(error)

    threads = [
        threading.Thread(target=write, args=(s, 1000 * (i + 1))) for i, s in enumerate(stores)
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert not errors
    assert sorted(s.value for s in statuses) == ['already_stored', 'inserted']
    assert stores[0].count(ALL) == stores[1].count(ALL) == 41
    for store in stores:
        store.close()


# -- C33 filters and UNKNOWN ---------------------------------------------------------------


@pytest.fixture
def filled(path: Path) -> SqliteExperienceStore:
    store = SqliteExperienceStore(path)
    hardware = environment_context(execution=ContextValue(ContextSource.DECLARED, 'hardware'))
    for experience in (
        FRANKA,
        ROBOTIQ,
        CONVENTIONAL,
        variant(FRANKA, 1, environment_context=hardware),
        variant(
            FRANKA,
            2,
            provenance=replace(
                FRANKA.provenance, values={**FRANKA.provenance.values, 'software_commit': 'abc123'}
            ),
        ),
        adaptive_experience('robotiq_2f85', None, repetition=1),
    ):
        store.insert(experience)
    return store


@pytest.mark.parametrize(
    ('selection', 'expected'),
    [
        (ExperienceFilter(), 6),
        (ExperienceFilter(gripper_id='franka_hand'), 4),
        (ExperienceFilter(gripper_id='robotiq_2f85', backend_id='trajectory'), 2),
        (ExperienceFilter(hardware_config_id=ROBOTIQ.hardware.config_id), 2),
        (ExperienceFilter(object_category='small'), 1),
        (ExperienceFilter(required_dimensions=('category',)), 5),
        (ExperienceFilter(required_dimensions=('category', 'mass_kg')), 0),
        (ExperienceFilter(execution='hardware'), 1),
        (ExperienceFilter(evidence_type='aperture_series'), 6),
        (ExperienceFilter(evidence_type='object_retention'), 0),
        (ExperienceFilter(observations_valid=True), 6),
        (ExperienceFilter(software_commit='abc123'), 1),
        (ExperienceFilter(schema_version='grasp-experience/0'), 0),
        (ExperienceFilter(outcome_label='unknown'), 6),
        (ExperienceFilter(outcome_label='success'), 0),
        (ExperienceFilter(outcome_label='failure'), 0),
        (ExperienceFilter(gripper_id='franka_hand', limit=2), 2),
    ],
)
def test_filters_select_exactly(
    filled: SqliteExperienceStore, selection: ExperienceFilter, expected: int
) -> None:
    found = filled.find(selection)
    assert len(found) == filled.count(selection) == expected
    everything = filled.find(ALL)
    if selection.limit is None:
        assert len([e for e in everything if selection.matches(e)]) == expected
    filled.close()


def test_unknown_outcomes_stay_unknown_through_the_store(filled: SqliteExperienceStore) -> None:
    assert {e.outcome.label.value for e in filled.find(ALL)} == {'unknown'}
    filled.close()

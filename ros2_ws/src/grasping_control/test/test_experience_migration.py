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
grasp-experience/2 and the database schema 3 migration (05A C03).

The historical data is the real store of the 04C recording run
(``results/experience_memory/recording_run/experiences.sql``: database
schema 2, 16 grasp-experience/1 experiences, both grippers and policies).
"""

from __future__ import annotations

import copy
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sqlite3
from typing import Any

from experience_fixtures import (
    adaptive_experience,
    adaptive_record,
    conventional_record,
    historical_database,
    historical_payloads,
    SIMULATION,
)
from grasping_control.memory.context import (
    ENVIRONMENT_ATTRIBUTES,
    OBJECT_ATTRIBUTES,
    PRE_GRASP_ENVIRONMENT,
    PRE_GRASP_OBJECT,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import (
    canonical_json,
    experience_from_dict,
    ExperienceError,
    IncompatibleSchemaError,
    NOT_IN_V1,
    ParameterSelection,
    SCHEMA_VERSION,
    upgrade_v1,
)
from grasping_control.memory.sqlite_store import DB_SCHEMA_VERSION, SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter, IntegrityError
import pytest

HISTORICAL = 16


@pytest.fixture
def history(tmp_path: Path) -> Path:
    return historical_database(tmp_path / 'experiences.db')


def _rows(path: Path, sql: str) -> list[tuple[Any, ...]]:
    with sqlite3.connect(path) as raw:
        return raw.execute(sql).fetchall()


# -- the version-2 schema -----------------------------------------------------------


def test_new_experiences_are_version_2_with_their_lineage() -> None:
    experience = adaptive_experience()
    assert experience.schema_version == SCHEMA_VERSION == 'grasp-experience/2'
    assert experience.provenance['schema_lineage'] == SCHEMA_VERSION
    assert experience.provenance['converter'] == 'trial-record-to-experience/2'
    assert tuple(experience.object_context.names) == OBJECT_ATTRIBUTES
    assert tuple(experience.environment_context.names) == ENVIRONMENT_ATTRIBUTES


def test_only_in_trial_measurements_are_not_pre_grasp_attributes() -> None:
    assert set(OBJECT_ATTRIBUTES) - set(PRE_GRASP_OBJECT) == {'contact_aperture_m'}
    assert set(ENVIRONMENT_ATTRIBUTES) - set(PRE_GRASP_ENVIRONMENT) == {'measured_load_n'}


def test_execution_times_come_from_the_record_wall_clock() -> None:
    record = adaptive_record()
    experience = convert(record, SIMULATION)
    execution = experience.execution
    assert execution.started_at == record['started']['wall'] == experience.recorded_at
    assert execution.finished_at == record['finished']['wall']
    assert execution.finished_at is not None and execution.finished_at >= execution.started_at


def test_the_hold_effort_and_parameter_source_are_recorded() -> None:
    adaptive = adaptive_experience('franka_hand')
    assert adaptive.parameter_selection == ParameterSelection('adaptive_frozen')
    assert adaptive.initial_parameters.hold_effort is not None
    conventional = convert(conventional_record(), SIMULATION)
    assert conventional.parameter_selection == ParameterSelection('frozen_profile')
    grip = conventional.initial_parameters
    assert grip.hold_effort == grip.effort  # the conventional grasp holds at its grasp effort


def test_a_policy_record_without_its_hold_effort_leaves_it_unknown() -> None:
    record = copy.deepcopy(adaptive_record())
    for key in ('initial_parameters', 'final_parameters'):
        del record['policy'][key]['hold_effort']  # as conventional-grasp-record/2 wrote it
    assert convert(record, SIMULATION).initial_parameters.hold_effort is None


@pytest.mark.parametrize(
    ('source', 'reference', 'policy'),
    [
        ('memory', None, 'memory_aware'),  # a memory selection names its decision
        ('adaptive_frozen', 'decision-1', 'memory_aware'),  # only memory has one
        ('memory', 'decision-1', 'adaptive'),  # an adaptive trial uses its frozen config
        ('frozen_profile', None, 'adaptive'),
        ('learned', None, 'adaptive'),
    ],
)
def test_inconsistent_parameter_sources_are_refused(
    source: str, reference: str | None, policy: str
) -> None:
    experience = adaptive_experience()
    with pytest.raises(ExperienceError):
        replace(
            experience,
            parameter_selection=ParameterSelection(source, reference),
            execution=replace(experience.execution, policy=policy),
        )


def test_a_memory_aware_trial_is_an_accepted_policy() -> None:
    experience = adaptive_experience()
    memory = replace(
        experience,
        parameter_selection=ParameterSelection('memory', 'decision-1'),
        execution=replace(experience.execution, policy='memory_aware'),
    )
    assert experience_from_dict(memory.to_dict()) == memory


def test_inconsistent_execution_times_are_refused() -> None:
    experience = adaptive_experience()
    execution = experience.execution
    assert execution.started_at is not None
    with pytest.raises(ExperienceError, match='after it starts'):
        replace(execution, finished_at=execution.started_at - 1.0)
    with pytest.raises(ExperienceError, match='finite'):
        replace(execution, finished_at=float('inf'))
    with pytest.raises(ExperienceError, match='execution start'):
        replace(experience, execution=replace(execution, started_at=execution.started_at - 5.0))


# -- upgrading a version-1 payload ------------------------------------------------


def test_every_historical_payload_upgrades_without_inventing_values() -> None:
    payloads = historical_payloads()
    assert len(payloads) == HISTORICAL
    assert {p['schema_version'] for p in payloads} == {'grasp-experience/1'}
    for payload in payloads:
        original = copy.deepcopy(payload)
        upgraded: Any = upgrade_v1(payload)
        assert payload == original  # the input is not changed
        experience = experience_from_dict(upgraded)
        assert experience.experience_id == payload['experience_id']
        assert experience.trial_ref == payload['trial_ref']
        # What version 1 knew is carried unchanged ...
        for name, value in payload['object_context'].items():
            assert upgraded['object_context'][name] == value
        for name in ('support', 'execution'):
            assert upgraded['environment_context'][name] == payload['environment_context'][name]
        for key in ('outcome', 'observations', 'hardware', 'adaptive_actions'):
            assert upgraded[key] == payload[key]
        # ... and what it did not record is unavailable, never inferred.
        new_object = set(OBJECT_ATTRIBUTES) - set(payload['object_context'])
        new_environment = set(ENVIRONMENT_ATTRIBUTES) - {'support', 'execution'}
        for name in new_object:
            assert upgraded['object_context'][name]['source'] == 'unavailable'
            assert upgraded['object_context'][name]['note'] == NOT_IN_V1
        for name in new_environment:
            assert upgraded['environment_context'][name]['source'] == 'unavailable'
            assert upgraded['environment_context'][name]['note'] == NOT_IN_V1
        assert experience.initial_parameters.hold_effort is None
        assert experience.final_parameters.hold_effort is None
        assert experience.execution.started_at == payload['recorded_at']
        assert experience.execution.finished_at is None
        expected = {'conventional': 'frozen_profile', 'adaptive': 'adaptive_frozen'}
        assert experience.parameter_selection == ParameterSelection(
            expected[payload['execution']['policy']]
        )
        assert experience.provenance['schema_lineage'] == ('grasp-experience/1>grasp-experience/2')
        assert experience.provenance['converter'] == payload['provenance']['converter']


def test_an_available_version_1_external_load_is_not_guessed() -> None:
    payload = historical_payloads()[0]
    payload['environment_context']['external_load'] = {
        'source': 'declared',
        'value': 'down_10n',
        'unit': '',
        'note': 'declared by the deployment',
    }
    with pytest.raises(ExperienceError, match='without guessing'):
        upgrade_v1(payload)


@pytest.mark.parametrize('field', ['object_context', 'execution', 'provenance'])
def test_a_malformed_version_1_payload_is_refused(field: str) -> None:
    payload = historical_payloads()[0]
    del payload[field]
    with pytest.raises(ExperienceError):
        upgrade_v1(payload)


def test_only_version_1_payloads_are_upgraded() -> None:
    with pytest.raises(IncompatibleSchemaError):
        upgrade_v1(adaptive_experience().to_dict())


# -- the database migration -------------------------------------------------------


def test_the_historical_store_migrates_and_keeps_every_original(history: Path) -> None:
    originals = {
        row[0]: (row[1], row[2])
        for row in _rows(history, 'SELECT experience_id, content_sha256, payload FROM experiences')
    }
    assert len(originals) == HISTORICAL
    with SqliteExperienceStore(history, clock=lambda: 1234.5) as store:
        assert store.db_schema_version == DB_SCHEMA_VERSION == 6
        experiences = store.find(ExperienceFilter())
        assert {e.experience_id for e in experiences} == set(originals)
        assert {e.schema_version for e in experiences} == {SCHEMA_VERSION}
        migrations = store.migrations()
    assert len(migrations) == HISTORICAL
    for migration in migrations:
        digest, payload = originals[migration.experience_id]
        assert (migration.original_sha256, migration.original_payload) == (digest, payload)
        assert hashlib.sha256(payload.encode('utf-8')).hexdigest() == digest
        assert (migration.from_schema, migration.to_schema) == (
            'grasp-experience/1',
            SCHEMA_VERSION,
        )
        assert migration.migrated_at == 1234.5
    by_id = {e.experience_id: e for e in experiences}
    for migration in migrations:
        assert by_id[migration.experience_id].content_sha256() == migration.migrated_sha256
    meta = dict(_rows(history, 'SELECT key, value FROM meta'))
    assert meta['experience_schema'] == SCHEMA_VERSION
    assert meta['db_schema_version'] == str(DB_SCHEMA_VERSION)


def test_the_migrated_store_answers_the_same_queries(history: Path) -> None:
    before = {
        (row[0], row[1])
        for row in _rows(history, 'SELECT experience_id, name FROM experience_dimensions')
    }
    with SqliteExperienceStore(history) as store:
        after = {
            (row[0], row[1])
            for row in _rows(history, 'SELECT experience_id, name FROM experience_dimensions')
        }
        assert after == before  # version 1 knew nothing more; nothing was added
        by_gripper = {
            g: store.count(ExperienceFilter(gripper_id=g)) for g in ('franka_hand', 'robotiq_2f85')
        }
    assert sum(by_gripper.values()) == HISTORICAL and all(by_gripper.values())


def test_reopening_a_migrated_store_changes_nothing(history: Path) -> None:
    with SqliteExperienceStore(history) as store:
        first = [e.to_dict() for e in store.find(ExperienceFilter())]
    with SqliteExperienceStore(history) as store:
        assert [e.to_dict() for e in store.find(ExperienceFilter())] == first
        assert len(store.migrations()) == HISTORICAL


def test_new_experiences_are_stored_beside_migrated_ones(history: Path) -> None:
    with SqliteExperienceStore(history) as store:
        store.insert(adaptive_experience())
        assert store.count(ExperienceFilter()) == HISTORICAL + 1
        assert len(store.migrations()) == HISTORICAL


def test_an_interrupted_migration_leaves_the_version_2_store(history: Path) -> None:
    before = _rows(history, 'SELECT experience_id, content_sha256, payload FROM experiences')

    def fault(point: str) -> None:
        if point == 'migrate-3:before-commit':
            raise RuntimeError('interrupted')

    with pytest.raises(RuntimeError, match='interrupted'):
        SqliteExperienceStore(history, fault=fault)
    assert _rows(history, 'SELECT experience_id, content_sha256, payload FROM experiences') == (
        before
    )
    meta = dict(_rows(history, 'SELECT key, value FROM meta'))
    assert (meta['db_schema_version'], meta['experience_schema']) == ('2', 'grasp-experience/1')
    tables = {row[0] for row in _rows(history, 'SELECT name FROM sqlite_master')}
    assert 'experience_migrations' not in tables
    with SqliteExperienceStore(history) as store:  # a later open completes it
        assert store.count(ExperienceFilter()) == HISTORICAL


def test_an_unmigratable_experience_refuses_the_whole_migration(history: Path) -> None:
    experience_id, payload = _rows(
        history, 'SELECT experience_id, payload FROM experiences ORDER BY experience_id'
    )[0]
    data = json.loads(payload)
    data['environment_context']['external_load'] = {
        'source': 'measured',
        'value': 10.0,
        'unit': 'N',
        'note': 'a load sensor',
    }
    text = canonical_json(data)
    with sqlite3.connect(history) as raw:
        raw.execute(
            'UPDATE experiences SET payload = ?, content_sha256 = ? WHERE experience_id = ?',
            (text, hashlib.sha256(text.encode('utf-8')).hexdigest(), experience_id),
        )
    before = _rows(history, 'SELECT experience_id, payload FROM experiences')
    with pytest.raises(IncompatibleSchemaError, match='cannot be migrated'):
        SqliteExperienceStore(history)
    assert _rows(history, 'SELECT experience_id, payload FROM experiences') == before
    meta = dict(_rows(history, 'SELECT key, value FROM meta'))
    assert meta['db_schema_version'] == '2'


def test_a_tampered_historical_payload_is_not_migrated(history: Path) -> None:
    with sqlite3.connect(history) as raw:
        raw.execute("UPDATE experiences SET payload = payload || ' ' WHERE rowid = 1")
    with pytest.raises(IntegrityError, match='does not match its hash'):
        SqliteExperienceStore(history)

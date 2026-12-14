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
SQLite experience store (C29-C31).

One database file (Python's sqlite3; no further dependency):

- **WAL** journal, ``synchronous=FULL``, foreign keys on and a busy timeout,
  so that readers never block a writer and several connections (threads
  or processes) can share the file;
- every write is one explicit transaction (``BEGIN IMMEDIATE`` ...
  ``COMMIT``); on any error it is rolled back and StoreError raised, so an
  interrupted or failed write leaves no partial experience;
- indexes on the filtered columns (gripper and backend, hardware
  configuration, declared category, outcome label, recorded time); object
  dimensions and evidence types in their own indexed tables;
- the payload is the experience's canonical JSON with its SHA-256; every
  read verifies the hash and the schema (IntegrityError otherwise);
- duplicates: the experience id (derived from the source record) and the
  trial reference are unique. Inserting the identical experience again
  changes nothing; the same identity with other content is refused;
- deletions are explicit and recorded (``deletions`` table).

**Versioning (C30).** ``meta`` holds the database schema version
(``DB_SCHEMA_VERSION``) and the experience schema it stores. Opening a file
with an older database schema migrates it, step by step, in one
transaction per step; a newer or unknown version, another application's
database or another experience schema is refused (IncompatibleSchemaError)
and the file is left unchanged.

**Version 3 (05A C03).** The stored experiences are rewritten from
``grasp-experience/1`` to ``/2`` (``experience.upgrade_v1``: attributes
version 1 did not record become unavailable, nothing is inferred). Each
original payload and its hash are kept in ``experience_migrations``, so the
migration can be audited and the version-1 data is never lost. Databases
before version 3 store ``grasp-experience/1``; from version 3 on,
``grasp-experience/2``.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator, Sequence
import contextlib
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import sqlite3
import threading
import time

from grasping_control.memory.experience import (
    Experience,
    experience_from_dict,
    ExperienceError,
    IncompatibleSchemaError,
    SCHEMA_VERSION,
    SCHEMA_VERSION_V1,
    upgrade_v1,
)
from grasping_control.memory.store import (
    Deletion,
    DuplicateExperienceError,
    ExperienceFilter,
    InsertStatus,
    IntegrityError,
    StoreError,
)

APPLICATION = 'grasping_control.memory'
DB_SCHEMA_VERSION = 3
BUSY_TIMEOUT_MS = 5000

# Version 1: the experiences table and its indexes.
SCHEMA_V1 = (
    'CREATE TABLE meta (key TEXT PRIMARY KEY, value TEXT NOT NULL)',
    """CREATE TABLE experiences (
        experience_id TEXT PRIMARY KEY,
        trial_ref TEXT NOT NULL UNIQUE,
        content_sha256 TEXT NOT NULL,
        schema_version TEXT NOT NULL,
        recorded_at REAL NOT NULL,
        gripper_id TEXT NOT NULL,
        backend_id TEXT NOT NULL,
        hardware_config_id TEXT NOT NULL,
        object_category TEXT,
        execution TEXT,
        outcome_label TEXT NOT NULL CHECK (outcome_label IN ('success', 'failure', 'unknown')),
        reliability TEXT NOT NULL CHECK (reliability IN ('direct', 'indirect', 'none')),
        observations_valid INTEGER NOT NULL CHECK (observations_valid IN (0, 1)),
        software_commit TEXT NOT NULL,
        payload TEXT NOT NULL,
        inserted_at REAL NOT NULL
    )""",
    'CREATE INDEX experiences_gripper ON experiences (gripper_id, backend_id)',
    'CREATE INDEX experiences_category ON experiences (object_category)',
    'CREATE INDEX experiences_outcome ON experiences (outcome_label)',
)

# Version 2: dimensions and evidence types as indexed rows, recorded
# deletions, an index on the hardware configuration and recorded time.
MIGRATION_V2 = (
    """CREATE TABLE experience_dimensions (
        experience_id TEXT NOT NULL REFERENCES experiences (experience_id) ON DELETE CASCADE,
        name TEXT NOT NULL,
        source TEXT NOT NULL CHECK (source IN ('declared', 'measured', 'estimated')),
        PRIMARY KEY (experience_id, name)
    )""",
    'CREATE INDEX dimensions_name ON experience_dimensions (name)',
    """CREATE TABLE experience_evidence (
        experience_id TEXT NOT NULL REFERENCES experiences (experience_id) ON DELETE CASCADE,
        evidence_type TEXT NOT NULL,
        PRIMARY KEY (experience_id, evidence_type)
    )""",
    'CREATE INDEX evidence_type ON experience_evidence (evidence_type)',
    """CREATE TABLE deletions (
        experience_id TEXT NOT NULL,
        trial_ref TEXT NOT NULL,
        reason TEXT NOT NULL CHECK (length(reason) > 0),
        deleted_at REAL NOT NULL
    )""",
    'CREATE INDEX experiences_hardware ON experiences (hardware_config_id)',
    'CREATE INDEX experiences_recorded ON experiences (recorded_at)',
)


# Version 3: grasp-experience/2 payloads; the version-1 originals kept.
MIGRATION_V3 = (
    """CREATE TABLE experience_migrations (
        experience_id TEXT NOT NULL,
        from_schema TEXT NOT NULL,
        to_schema TEXT NOT NULL,
        original_sha256 TEXT NOT NULL,
        original_payload TEXT NOT NULL,
        migrated_sha256 TEXT NOT NULL,
        migrated_at REAL NOT NULL,
        PRIMARY KEY (experience_id, from_schema)
    )""",
)


def experience_schema_of(db_schema_version: int) -> str:
    """Return the experience schema a database of ``db_schema_version`` stores."""
    return SCHEMA_VERSION_V1 if db_schema_version < 3 else SCHEMA_VERSION


def _create_v1(connection: sqlite3.Connection) -> None:
    for statement in SCHEMA_V1:
        connection.execute(statement)
    connection.executemany(
        'INSERT INTO meta (key, value) VALUES (?, ?)',
        [
            ('application', APPLICATION),
            ('db_schema_version', '1'),
            ('experience_schema', SCHEMA_VERSION_V1),
        ],
    )


def _migrate_v2(connection: sqlite3.Connection, _now: float) -> None:
    for statement in MIGRATION_V2:
        connection.execute(statement)
    # Data migration: index the dimensions and evidence of stored experiences.
    rows = connection.execute('SELECT experience_id, payload FROM experiences').fetchall()
    for experience_id, payload in rows:
        data = json.loads(payload)
        _index_rows(connection, experience_id, data)


def _migrate_v3(connection: sqlite3.Connection, now: float) -> None:
    for statement in MIGRATION_V3:
        connection.execute(statement)
    rows = connection.execute(
        'SELECT experience_id, content_sha256, schema_version, payload FROM experiences '
        'ORDER BY experience_id'
    ).fetchall()
    for experience_id, digest, schema, payload in rows:
        if hashlib.sha256(str(payload).encode('utf-8')).hexdigest() != digest:
            raise IntegrityError(f'{experience_id}: the payload does not match its hash')
        if schema != SCHEMA_VERSION_V1:
            raise IncompatibleSchemaError(f'{experience_id}: stored schema {schema!r}')
        try:
            upgraded = experience_from_dict(upgrade_v1(json.loads(payload)))
        except (ExperienceError, json.JSONDecodeError) as error:
            raise IncompatibleSchemaError(
                f'{experience_id} cannot be migrated to {SCHEMA_VERSION}: {error}'
            ) from error
        if upgraded.experience_id != experience_id:
            raise IntegrityError(f'{experience_id}: the payload names another experience')
        migrated = upgraded.canonical_json()
        migrated_digest = upgraded.content_sha256()
        connection.execute(
            'INSERT INTO experience_migrations (experience_id, from_schema, to_schema, '
            'original_sha256, original_payload, migrated_sha256, migrated_at) '
            'VALUES (?, ?, ?, ?, ?, ?, ?)',
            (experience_id, schema, SCHEMA_VERSION, digest, payload, migrated_digest, now),
        )
        connection.execute(
            'UPDATE experiences SET content_sha256 = ?, schema_version = ?, payload = ? '
            'WHERE experience_id = ?',
            (migrated_digest, SCHEMA_VERSION, migrated, experience_id),
        )
        for table in ('experience_dimensions', 'experience_evidence'):
            connection.execute(f'DELETE FROM {table} WHERE experience_id = ?', (experience_id,))
        _index_rows(connection, experience_id, upgraded.to_dict())
    connection.execute(
        "UPDATE meta SET value = ? WHERE key = 'experience_schema'", (SCHEMA_VERSION,)
    )


MIGRATIONS: dict[int, Callable[[sqlite3.Connection, float], None]] = {
    2: _migrate_v2,
    3: _migrate_v3,
}


def _index_rows(
    connection: sqlite3.Connection, experience_id: str, data: dict[str, object]
) -> None:
    objects = data['object_context']
    assert isinstance(objects, dict)
    connection.executemany(
        'INSERT INTO experience_dimensions (experience_id, name, source) VALUES (?, ?, ?)',
        [
            (experience_id, name, value['source'])
            for name, value in objects.items()
            if value['source'] != 'unavailable'
        ],
    )
    outcome = data['outcome']
    assert isinstance(outcome, dict)
    types = sorted({str(e['evidence_type']) for e in outcome['evidence']})
    connection.executemany(
        'INSERT INTO experience_evidence (experience_id, evidence_type) VALUES (?, ?)',
        [(experience_id, t) for t in types],
    )


@dataclass(frozen=True)
class Migration:
    """One stored experience rewritten into a newer experience schema."""

    experience_id: str
    from_schema: str
    to_schema: str
    original_sha256: str
    original_payload: str  # the payload as it was stored, unchanged
    migrated_sha256: str
    migrated_at: float


class SqliteExperienceStore:
    """An ExperienceStore in one SQLite file (an ExperienceStore)."""

    def __init__(
        self,
        path: Path | str,
        fault: Callable[[str], None] | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        """
        Open (creating or migrating) the store at ``path``.

        ``fault`` is called at named points inside write transactions; a
        test raises from it to interrupt a write. Raise
        IncompatibleSchemaError for a database this code must not change
        and IntegrityError for a corrupt file.
        """
        self.path = Path(path)
        self._fault = fault or (lambda _point: None)
        self._clock = clock
        self._lock = threading.Lock()
        try:
            self._db = sqlite3.connect(
                str(self.path),
                isolation_level=None,  # explicit transactions only
                timeout=BUSY_TIMEOUT_MS / 1000.0,
                check_same_thread=False,
            )
        except sqlite3.Error as error:
            raise StoreError(f'cannot open {self.path}: {error}') from error
        try:
            self._configure()
            self._check_integrity()
            self._upgrade()
        except BaseException:
            self._db.close()
            raise

    # -- opening -------------------------------------------------------------------

    def _configure(self) -> None:
        try:
            mode = self._db.execute('PRAGMA journal_mode=WAL').fetchone()[0]
            self._db.execute('PRAGMA synchronous=FULL')
            self._db.execute('PRAGMA foreign_keys=ON')
            self._db.execute(f'PRAGMA busy_timeout={BUSY_TIMEOUT_MS}')
        except sqlite3.DatabaseError as error:
            raise IntegrityError(
                f'{self.path} is not a usable SQLite database: {error}'
            ) from error
        if str(mode).lower() != 'wal':
            raise StoreError(f'{self.path}: WAL journal mode unavailable ({mode})')

    def _check_integrity(self) -> None:
        try:
            result = self._db.execute('PRAGMA quick_check').fetchone()[0]
        except sqlite3.DatabaseError as error:
            raise IntegrityError(f'{self.path}: integrity check failed: {error}') from error
        if result != 'ok':
            raise IntegrityError(f'{self.path}: integrity check failed: {result}')

    def _upgrade(self) -> None:
        with self._transaction('create'):
            tables = {
                row[0]
                for row in self._db.execute("SELECT name FROM sqlite_master WHERE type = 'table'")
            }
            if not tables:
                _create_v1(self._db)
            elif 'meta' not in tables:
                raise IncompatibleSchemaError(f'{self.path} is not an experience store')
        version = self._version()
        while version < DB_SCHEMA_VERSION:
            target = version + 1
            with self._transaction(f'migrate-{target}'):
                MIGRATIONS[target](self._db, self._clock())
                self._db.execute(
                    "UPDATE meta SET value = ? WHERE key = 'db_schema_version'", (str(target),)
                )
            version = target

    def _version(self) -> int:
        meta = dict(self._db.execute('SELECT key, value FROM meta').fetchall())
        if meta.get('application') != APPLICATION:
            raise IncompatibleSchemaError(f'{self.path} belongs to {meta.get("application")!r}')
        try:
            version = int(meta['db_schema_version'])
        except (KeyError, ValueError) as error:
            raise IncompatibleSchemaError(f'{self.path}: no database schema version') from error
        if version > DB_SCHEMA_VERSION or version < 1:
            raise IncompatibleSchemaError(
                f'{self.path} has database schema {version}; this code reads up to '
                f'{DB_SCHEMA_VERSION}'
            )
        expected = experience_schema_of(version)
        if meta.get('experience_schema') != expected:
            raise IncompatibleSchemaError(
                f'{self.path} stores {meta.get("experience_schema")!r}, not {expected!r}'
            )
        return version

    @property
    def db_schema_version(self) -> int:
        """Return the database's schema version."""
        with self._lock:
            return self._version()

    # -- transactions ------------------------------------------------------------

    @contextlib.contextmanager
    def _transaction(self, name: str) -> Iterator[None]:
        """Run one write transaction; roll back on any error."""
        try:
            self._db.execute('BEGIN IMMEDIATE')
        except sqlite3.Error as error:
            raise StoreError(f'{name}: cannot start a transaction: {error}') from error
        try:
            yield
            self._fault(f'{name}:before-commit')
            self._db.execute('COMMIT')
        except BaseException as error:
            with contextlib.suppress(sqlite3.Error):
                self._db.execute('ROLLBACK')
            if isinstance(error, sqlite3.Error):
                raise StoreError(f'{name}: {error}; nothing was changed') from error
            raise

    # -- ExperienceStore --------------------------------------------------------------

    def insert(self, experience: Experience) -> InsertStatus:
        """Store ``experience`` atomically (see ExperienceStore.insert)."""
        payload = experience.canonical_json()
        digest = hashlib.sha256(payload.encode('utf-8')).hexdigest()
        category = experience.object_context.get('category')
        execution = experience.environment_context.get('execution')
        with self._lock, self._transaction('insert'):
            rows = self._db.execute(
                'SELECT experience_id, trial_ref, content_sha256 FROM experiences '
                'WHERE experience_id = ? OR trial_ref = ?',
                (experience.experience_id, experience.trial_ref),
            ).fetchall()
            for experience_id, trial_ref, stored in rows:
                if (
                    experience_id == experience.experience_id
                    and trial_ref == experience.trial_ref
                    and stored == digest
                ):
                    return InsertStatus.ALREADY_STORED
                raise DuplicateExperienceError(
                    f'{experience.experience_id} ({experience.trial_ref}) conflicts with the '
                    f'stored {experience_id} ({trial_ref})'
                )
            self._db.execute(
                'INSERT INTO experiences (experience_id, trial_ref, content_sha256, '
                'schema_version, recorded_at, gripper_id, backend_id, hardware_config_id, '
                'object_category, execution, outcome_label, reliability, observations_valid, '
                'software_commit, payload, inserted_at) '
                'VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                (
                    experience.experience_id,
                    experience.trial_ref,
                    digest,
                    experience.schema_version,
                    experience.recorded_at,
                    experience.hardware.gripper_id,
                    experience.hardware.backend_id,
                    experience.hardware.config_id,
                    category.value if category.available else None,
                    execution.value if execution.available else None,
                    experience.outcome.label.value,
                    experience.outcome.reliability.value,
                    int(experience.measurement_validity.valid),
                    experience.provenance['software_commit'],
                    payload,
                    self._clock(),
                ),
            )
            self._fault('insert:after-experience')
            _index_rows(self._db, experience.experience_id, experience.to_dict())
        return InsertStatus.INSERTED

    def get(self, experience_id: str) -> Experience | None:
        """Return the stored experience, verified, or None."""
        with self._lock:
            row = self._read(
                'SELECT experience_id, content_sha256, schema_version, payload FROM experiences '
                'WHERE experience_id = ?',
                (experience_id,),
            )
        return None if not row else _verified(*row[0])

    def find(self, selection: ExperienceFilter) -> Sequence[Experience]:
        """Return the matching experiences, oldest first, each verified."""
        where, parameters = _where(selection)
        limit = '' if selection.limit is None else f' LIMIT {int(selection.limit)}'
        with self._lock:
            rows = self._read(
                'SELECT experience_id, content_sha256, schema_version, payload FROM experiences'
                f'{where} ORDER BY recorded_at, experience_id{limit}',
                parameters,
            )
        found = [_verified(*row) for row in rows]
        # The SQL and the reference semantics must agree.
        if not all(selection.matches(e) for e in found):
            raise IntegrityError('a stored experience contradicts its indexed columns')
        return found

    def count(self, selection: ExperienceFilter) -> int:
        """Return how many experiences match."""
        where, parameters = _where(selection)
        with self._lock:
            rows = self._read(f'SELECT COUNT(*) FROM experiences{where}', parameters)
        total = int(str(rows[0][0]))
        return total if selection.limit is None else min(total, selection.limit)

    def delete(self, experience_id: str, reason: str) -> bool:
        """Delete one experience explicitly, recording why; return whether it existed."""
        if not reason.strip():
            raise ValueError('a deletion needs a reason')
        with self._lock, self._transaction('delete'):
            row = self._db.execute(
                'SELECT trial_ref FROM experiences WHERE experience_id = ?', (experience_id,)
            ).fetchone()
            if row is None:
                return False
            self._db.execute('DELETE FROM experiences WHERE experience_id = ?', (experience_id,))
            self._fault('delete:after-delete')
            self._db.execute(
                'INSERT INTO deletions (experience_id, trial_ref, reason, deleted_at) '
                'VALUES (?, ?, ?, ?)',
                (experience_id, row[0], reason, self._clock()),
            )
        return True

    def deletions(self) -> Sequence[Deletion]:
        """Return the record of explicit deletions, oldest first."""
        with self._lock:
            rows = self._read(
                'SELECT experience_id, reason, deleted_at FROM deletions ORDER BY rowid', ()
            )
        return [Deletion(str(a), str(b), float(str(c))) for a, b, c in rows]

    def migrations(self) -> Sequence[Migration]:
        """Return the record of migrated experiences (the originals kept), by id."""
        with self._lock:
            rows = self._read(
                'SELECT experience_id, from_schema, to_schema, original_sha256, '
                'original_payload, migrated_sha256, migrated_at FROM experience_migrations '
                'ORDER BY experience_id, from_schema',
                (),
            )
        return [
            Migration(str(a), str(b), str(c), str(d), str(e), str(f), float(str(g)))
            for a, b, c, d, e, f, g in rows
        ]

    def close(self) -> None:
        """Close the connection (the WAL is checkpointed by SQLite)."""
        with self._lock:
            self._db.close()

    def __enter__(self) -> SqliteExperienceStore:
        """Return the open store."""
        return self

    def __exit__(self, *_: object) -> None:
        """Close the store."""
        self.close()

    def _read(self, sql: str, parameters: Sequence[object]) -> list[tuple[object, ...]]:
        try:
            return self._db.execute(sql, tuple(parameters)).fetchall()
        except sqlite3.DatabaseError as error:
            raise StoreError(f'read failed: {error}') from error


def _verified(
    experience_id: object, content_sha256: object, schema_version: object, payload: object
) -> Experience:
    if schema_version != SCHEMA_VERSION:
        raise IncompatibleSchemaError(
            f'{experience_id}: stored schema {schema_version!r} is not {SCHEMA_VERSION!r}'
        )
    text = str(payload)
    if hashlib.sha256(text.encode('utf-8')).hexdigest() != content_sha256:
        raise IntegrityError(f'{experience_id}: the payload does not match its hash')
    try:
        experience = experience_from_dict(json.loads(text))
    except (ExperienceError, json.JSONDecodeError) as error:
        if isinstance(error, IncompatibleSchemaError):
            raise
        raise IntegrityError(f'{experience_id}: stored payload is invalid: {error}') from error
    if experience.experience_id != experience_id or experience.content_sha256() != content_sha256:
        raise IntegrityError(f'{experience_id}: the payload is not the stored experience')
    return experience


def _where(selection: ExperienceFilter) -> tuple[str, list[object]]:
    clauses: list[str] = []
    parameters: list[object] = []
    columns = (
        ('gripper_id', selection.gripper_id),
        ('backend_id', selection.backend_id),
        ('hardware_config_id', selection.hardware_config_id),
        ('object_category', selection.object_category),
        ('execution', selection.execution),
        ('outcome_label', selection.outcome_label),
        ('software_commit', selection.software_commit),
        ('schema_version', selection.schema_version),
    )
    for column, value in columns:
        if value is not None:
            clauses.append(f'{column} = ?')
            parameters.append(value)
    if selection.observations_valid is not None:
        clauses.append('observations_valid = ?')
        parameters.append(int(selection.observations_valid))
    for name in selection.required_dimensions:
        clauses.append(
            'EXISTS (SELECT 1 FROM experience_dimensions d '
            'WHERE d.experience_id = experiences.experience_id AND d.name = ?)'
        )
        parameters.append(name)
    if selection.evidence_type is not None:
        clauses.append(
            'EXISTS (SELECT 1 FROM experience_evidence v '
            'WHERE v.experience_id = experiences.experience_id AND v.evidence_type = ?)'
        )
        parameters.append(selection.evidence_type)
    return (' WHERE ' + ' AND '.join(clauses) if clauses else ''), parameters

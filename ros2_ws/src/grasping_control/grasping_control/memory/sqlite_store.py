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

**Version 4 (05A C06): delayed confirmations.** ``submit_confirmation``
stores an ``outcome-confirmation/1`` (``confirmation``) about a stored
trial in one transaction. Confirmations are append-only: nothing is
updated or deleted, the experience's own outcome evidence is never
changed, and a correction is a new confirmation that ``amends`` an earlier
one (same trial, source and kind; one amendment per confirmation). A
submission is refused, and the refusal recorded with its payload in
``confirmation_rejections``, when it is malformed, unauthorised under the
store's ``ConfirmationPolicy``, about an unknown trial, observed before
the trial started, arriving in the future, an invalid amendment, or when
it contradicts the same source's standing confirmation without amending
it. The identical confirmation submitted again changes nothing.
Contradictions between *different* sources are stored and left for the
outcome resolution (``outcome``) to report as unresolved.

**Version 5 (05A C20): the memory decision audit trail.**
``record_decision`` stores every memory-aware decision (``advisor``) before
its trial runs: the query, the retrieved and rejected experiences with
similarity, coverage and reliability, the candidate and final parameters,
the fallback reasons and the configuration versions, as canonical JSON
with its SHA-256, keyed by the decision reference. ``link_execution``
records, after the trial, which experience executed the decision and the
application's outcome label (not a confirmation). Both tables are
append-only; the same decision recorded again changes nothing, other
content under the same reference is refused.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator, Mapping, Sequence
import contextlib
from dataclasses import dataclass
from enum import Enum
import hashlib
import json
from pathlib import Path
import sqlite3
import threading
import time

from grasping_control.memory.confirmation import (
    Confirmation,
    confirmation_from_dict,
    ConfirmationError,
    ConfirmationPolicy,
)
from grasping_control.memory.experience import (
    canonical_json,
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
from grasping_control.memory.supervision import StoredLabel, SupervisionError, SupervisoryLabel

APPLICATION = 'grasping_control.memory'
DB_SCHEMA_VERSION = 6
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


# Version 4: delayed confirmations (append-only) and refused submissions.
MIGRATION_V4 = (
    """CREATE TABLE confirmations (
        confirmation_id TEXT PRIMARY KEY,
        experience_id TEXT NOT NULL,
        trial_ref TEXT NOT NULL,
        kind TEXT NOT NULL CHECK (kind IN ('task_level', 'operator')),
        source_id TEXT NOT NULL,
        outcome TEXT NOT NULL CHECK (outcome IN ('success', 'failure')),
        grasp_causality TEXT NOT NULL CHECK (grasp_causality IN ('established', 'ambiguous')),
        reliability TEXT NOT NULL CHECK (reliability IN ('direct', 'indirect')),
        observed_at REAL NOT NULL,
        received_at REAL NOT NULL CHECK (received_at >= observed_at),
        stored_at REAL NOT NULL,
        synthetic INTEGER NOT NULL CHECK (synthetic IN (0, 1)),
        amends TEXT UNIQUE REFERENCES confirmations (confirmation_id),
        policy_version TEXT NOT NULL,
        content_sha256 TEXT NOT NULL,
        payload TEXT NOT NULL
    )""",
    'CREATE INDEX confirmations_trial ON confirmations (trial_ref, stored_at)',
    'CREATE INDEX confirmations_experience ON confirmations (experience_id)',
    """CREATE TABLE confirmation_rejections (
        trial_ref TEXT,
        confirmation_id TEXT,
        reason TEXT NOT NULL CHECK (reason IN (
            'malformed', 'unauthorised', 'unknown_trial', 'observed_before_trial',
            'arrives_in_future', 'invalid_amendment', 'contradicts_without_amendment'
        )),
        detail TEXT NOT NULL,
        payload TEXT NOT NULL,
        rejected_at REAL NOT NULL
    )""",
    # Append-only: stored confirmations are never changed or removed.
    """CREATE TRIGGER confirmations_no_update BEFORE UPDATE ON confirmations
        BEGIN SELECT RAISE(ABORT, 'confirmations are append-only'); END""",
    """CREATE TRIGGER confirmations_no_delete BEFORE DELETE ON confirmations
        BEGIN SELECT RAISE(ABORT, 'confirmations are append-only'); END""",
)
# Version 5: memory decisions and the trials that executed them (append-only).
MIGRATION_V5 = (
    """CREATE TABLE memory_decisions (
        decision_ref TEXT PRIMARY KEY,
        trial_id TEXT NOT NULL,
        decision_time REAL NOT NULL,
        source TEXT NOT NULL CHECK (source IN ('memory', 'adaptive_frozen')),
        selection_config_sha256 TEXT NOT NULL,
        content_sha256 TEXT NOT NULL,
        payload TEXT NOT NULL,
        stored_at REAL NOT NULL
    )""",
    'CREATE INDEX memory_decisions_trial ON memory_decisions (trial_id, decision_time)',
    """CREATE TABLE decision_executions (
        decision_ref TEXT PRIMARY KEY REFERENCES memory_decisions (decision_ref),
        experience_id TEXT NOT NULL REFERENCES experiences (experience_id),
        trial_ref TEXT NOT NULL,
        parameter_source TEXT NOT NULL CHECK (parameter_source IN ('memory', 'adaptive_frozen')),
        outcome_label TEXT NOT NULL,
        linked_at REAL NOT NULL
    )""",
    """CREATE TRIGGER memory_decisions_no_update BEFORE UPDATE ON memory_decisions
        BEGIN SELECT RAISE(ABORT, 'memory decisions are append-only'); END""",
    """CREATE TRIGGER memory_decisions_no_delete BEFORE DELETE ON memory_decisions
        BEGIN SELECT RAISE(ABORT, 'memory decisions are append-only'); END""",
    """CREATE TRIGGER decision_executions_no_update BEFORE UPDATE ON decision_executions
        BEGIN SELECT RAISE(ABORT, 'decision executions are append-only'); END""",
    """CREATE TRIGGER decision_executions_no_delete BEFORE DELETE ON decision_executions
        BEGIN SELECT RAISE(ABORT, 'decision executions are append-only'); END""",
)
# How far in the future (s) a confirmation's arrival time may be (clock skew).
CLOCK_TOLERANCE_S = 5.0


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


def _migrate_v4(connection: sqlite3.Connection, _now: float) -> None:
    for statement in MIGRATION_V4:
        connection.execute(statement)


def _migrate_v5(connection: sqlite3.Connection, _now: float) -> None:
    for statement in MIGRATION_V5:
        connection.execute(statement)


# Version 6 (05E C03): offline supervisory outcome labels (supervision.py), a
# record kind of their own: not experiences' outcomes, not confirmations. One
# label per experience; append-only.
MIGRATION_V6 = (
    """CREATE TABLE supervisory_labels (
        label_id TEXT PRIMARY KEY,
        experience_id TEXT NOT NULL UNIQUE REFERENCES experiences (experience_id),
        trial_ref TEXT NOT NULL,
        label_source TEXT NOT NULL,
        criterion_version TEXT NOT NULL,
        supervisory_outcome TEXT CHECK (supervisory_outcome IN ('success', 'failure')),
        evaluation_valid INTEGER NOT NULL CHECK (evaluation_valid IN (0, 1)),
        generated_at REAL NOT NULL,
        stored_at REAL NOT NULL,
        content_sha256 TEXT NOT NULL,
        payload TEXT NOT NULL,
        CHECK ((evaluation_valid = 1) = (supervisory_outcome IS NOT NULL))
    )""",
    'CREATE INDEX supervisory_labels_trial ON supervisory_labels (trial_ref)',
    """CREATE TRIGGER supervisory_labels_no_update BEFORE UPDATE ON supervisory_labels
        BEGIN SELECT RAISE(ABORT, 'supervisory labels are append-only'); END""",
    """CREATE TRIGGER supervisory_labels_no_delete BEFORE DELETE ON supervisory_labels
        BEGIN SELECT RAISE(ABORT, 'supervisory labels are append-only'); END""",
)


def _migrate_v6(connection: sqlite3.Connection, _now: float) -> None:
    for statement in MIGRATION_V6:
        connection.execute(statement)


MIGRATIONS: dict[int, Callable[[sqlite3.Connection, float], None]] = {
    2: _migrate_v2,
    3: _migrate_v3,
    4: _migrate_v4,
    5: _migrate_v5,
    6: _migrate_v6,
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


class ConfirmationStatus(Enum):
    """What a confirmation submission did."""

    STORED = 'stored'
    ALREADY_STORED = 'already_stored'  # the identical confirmation was stored before
    REJECTED = 'rejected'  # refused; the refusal is recorded


@dataclass(frozen=True)
class ConfirmationReceipt:
    """The answer to one confirmation submission."""

    status: ConfirmationStatus
    confirmation_id: str | None  # None for a payload that is not a confirmation
    reason: str | None = None  # a rejection's reason code
    detail: str = ''


@dataclass(frozen=True)
class StoredConfirmation:
    """A stored confirmation and when the store accepted it."""

    confirmation: Confirmation
    stored_at: float
    policy_version: str

    @property
    def confirmation_id(self) -> str:
        """Return the confirmation's id."""
        return self.confirmation.confirmation_id


@dataclass(frozen=True)
class ConfirmationRejection:
    """A refused confirmation submission, as recorded."""

    trial_ref: str | None
    confirmation_id: str | None
    reason: str
    detail: str
    payload: str
    rejected_at: float


class _RejectedError(Exception):
    def __init__(self, reason: str, detail: str) -> None:
        super().__init__(detail)
        self.reason = reason
        self.detail = detail


@dataclass(frozen=True)
class StoredDecision:
    """A recorded memory decision and, once known, the trial that executed it."""

    decision_ref: str
    trial_id: str
    decision_time: float
    source: str
    record: Mapping[str, object]
    stored_at: float
    execution: Mapping[str, object] | None = None  # experience, trial, outcome label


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
        confirmation_policy: ConfirmationPolicy | None = None,
    ) -> None:
        """
        Open (creating or migrating) the store at ``path``.

        ``fault`` is called at named points inside write transactions; a
        test raises from it to interrupt a write. Raise
        IncompatibleSchemaError for a database this code must not change
        and IntegrityError for a corrupt file. ``confirmation_policy``
        authorises confirmation sources; the default authorises none.
        """
        self.path = Path(path)
        self.confirmation_policy = confirmation_policy or ConfirmationPolicy()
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

    def find_as_of(
        self, selection: ExperienceFilter, stored_by: float
    ) -> Sequence[tuple[Experience, float]]:
        """
        Return the matching experiences the store held at ``stored_by``, with their insertion time.

        Oldest first, each verified (as-of reading, 05A C08).
        """
        where, parameters = _where(selection)
        where = f'{where} AND inserted_at <= ?' if where else ' WHERE inserted_at <= ?'
        limit = '' if selection.limit is None else f' LIMIT {int(selection.limit)}'
        with self._lock:
            rows = self._read(
                'SELECT experience_id, content_sha256, schema_version, payload, inserted_at '
                f'FROM experiences{where} ORDER BY recorded_at, experience_id{limit}',
                [*parameters, stored_by],
            )
        found = [(_verified(*row[:4]), float(str(row[4]))) for row in rows]
        if not all(selection.matches(e) for e, _ in found):
            raise IntegrityError('a stored experience contradicts its indexed columns')
        return found

    def count_stored_after(self, selection: ExperienceFilter, stored_after: float) -> int:
        """Return how many matching experiences were stored after ``stored_after``."""
        where, parameters = _where(selection)
        where = f'{where} AND inserted_at > ?' if where else ' WHERE inserted_at > ?'
        with self._lock:
            rows = self._read(
                f'SELECT COUNT(*) FROM experiences{where}', [*parameters, stored_after]
            )
        return int(str(rows[0][0]))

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

    # -- confirmations (05A C06) ----------------------------------------------------

    def submit_confirmation(
        self, submitted: Confirmation | Mapping[str, object]
    ) -> ConfirmationReceipt:
        """
        Store a delayed confirmation atomically, or record why it is refused.

        Never raises for a refused confirmation (the receipt says why);
        raises StoreError only when the database itself fails, in which
        case nothing was recorded.
        """
        if isinstance(submitted, Confirmation):
            confirmation: Confirmation | None = submitted
            payload = submitted.canonical_json()
        else:
            try:
                payload = canonical_json(submitted)
            except (TypeError, ValueError):
                payload = repr(submitted)
            try:
                confirmation = confirmation_from_dict(submitted)
            except ConfirmationError as error:
                trial = submitted.get('trial_ref') if isinstance(submitted, Mapping) else None
                return self._reject(
                    None if trial is None else str(trial), None, 'malformed', str(error), payload
                )
        assert confirmation is not None
        identifier = confirmation.confirmation_id
        refusal = self.confirmation_policy.refusal(confirmation)
        if refusal is not None:
            return self._reject(
                confirmation.trial_ref, identifier, 'unauthorised', refusal, payload
            )
        with self._lock:
            try:
                with self._transaction('confirm'):
                    stored = self._db.execute(
                        'SELECT 1 FROM confirmations WHERE confirmation_id = ?', (identifier,)
                    ).fetchone()
                    if stored is not None:
                        return ConfirmationReceipt(ConfirmationStatus.ALREADY_STORED, identifier)
                    self._check_confirmation(confirmation)
                    self._db.execute(
                        'INSERT INTO confirmations (confirmation_id, experience_id, trial_ref, '
                        'kind, source_id, outcome, grasp_causality, reliability, observed_at, '
                        'received_at, stored_at, synthetic, amends, policy_version, '
                        'content_sha256, payload) '
                        'VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                        (
                            identifier,
                            confirmation.experience_id,
                            confirmation.trial_ref,
                            confirmation.kind.value,
                            confirmation.source_id,
                            confirmation.outcome.value,
                            confirmation.grasp_causality.value,
                            confirmation.reliability.value,
                            confirmation.observed_at,
                            confirmation.received_at,
                            self._clock(),
                            int(confirmation.synthetic),
                            confirmation.amends,
                            self.confirmation_policy.version,
                            hashlib.sha256(payload.encode('utf-8')).hexdigest(),
                            payload,
                        ),
                    )
                    self._fault('confirm:after-insert')
            except _RejectedError as error:
                rejection = error  # recorded below, outside the rolled-back transaction
            else:
                return ConfirmationReceipt(ConfirmationStatus.STORED, identifier)
        return self._reject(
            confirmation.trial_ref, identifier, rejection.reason, rejection.detail, payload
        )

    def _check_confirmation(self, confirmation: Confirmation) -> None:
        """Raise _RejectedError when ``confirmation`` cannot be stored (inside a transaction)."""
        row = self._db.execute(
            'SELECT trial_ref, recorded_at FROM experiences WHERE experience_id = ?',
            (confirmation.experience_id,),
        ).fetchone()
        if row is None or row[0] != confirmation.trial_ref:
            raise _RejectedError('unknown_trial', 'no stored experience has this id and trial')
        if confirmation.observed_at < float(row[1]):
            raise _RejectedError(
                'observed_before_trial', 'the outcome was observed before the trial'
            )
        if confirmation.received_at > self._clock() + CLOCK_TOLERANCE_S:
            raise _RejectedError('arrives_in_future', 'the arrival time is in the future')
        standing = self._standing(confirmation)
        if confirmation.amends is not None:
            amended = self._db.execute(
                'SELECT trial_ref, source_id, kind FROM confirmations WHERE confirmation_id = ?',
                (confirmation.amends,),
            ).fetchone()
            if amended is None:
                raise _RejectedError('invalid_amendment', 'the amended confirmation is not stored')
            if tuple(amended) != (
                confirmation.trial_ref,
                confirmation.source_id,
                confirmation.kind.value,
            ):
                raise _RejectedError(
                    'invalid_amendment', 'only the same source amends its own confirmation'
                )
            if confirmation.amends != standing:
                raise _RejectedError(
                    'invalid_amendment', 'only the standing (latest) confirmation is amended'
                )
            return
        if standing is not None:
            previous = self._db.execute(
                'SELECT outcome, grasp_causality FROM confirmations WHERE confirmation_id = ?',
                (standing,),
            ).fetchone()
            if tuple(previous) != (
                confirmation.outcome.value,
                confirmation.grasp_causality.value,
            ):
                raise _RejectedError(
                    'contradicts_without_amendment',
                    f'contradicts {standing} of the same source; submit an amendment',
                )

    def _standing(self, confirmation: Confirmation) -> str | None:
        """Return the same source's latest (not amended) confirmation of the trial."""
        rows = self._db.execute(
            'SELECT c.confirmation_id FROM confirmations c WHERE c.trial_ref = ? '
            'AND c.source_id = ? AND c.kind = ? AND NOT EXISTS '
            '(SELECT 1 FROM confirmations a WHERE a.amends = c.confirmation_id) '
            'ORDER BY c.stored_at DESC, c.rowid DESC',
            (confirmation.trial_ref, confirmation.source_id, confirmation.kind.value),
        ).fetchall()
        return None if not rows else str(rows[0][0])

    def _reject(
        self,
        trial: str | None,
        identifier: str | None,
        reason: str,
        detail: str,
        payload: str,
    ) -> ConfirmationReceipt:
        with self._lock, self._transaction('reject'):
            self._db.execute(
                'INSERT INTO confirmation_rejections (trial_ref, confirmation_id, reason, '
                'detail, payload, rejected_at) VALUES (?, ?, ?, ?, ?, ?)',
                (trial, identifier, reason, detail, payload, self._clock()),
            )
        return ConfirmationReceipt(ConfirmationStatus.REJECTED, identifier, reason, detail)

    def confirmations(
        self, trial_ref: str | None = None, stored_by: float | None = None
    ) -> Sequence[StoredConfirmation]:
        """
        Return stored confirmations, in the order they were stored, each verified.

        ``trial_ref`` selects one trial's; ``stored_by`` only those the store
        had accepted by that time (as-of reading, C08).
        """
        clauses: list[str] = []
        parameters: list[object] = []
        if trial_ref is not None:
            clauses.append('trial_ref = ?')
            parameters.append(trial_ref)
        if stored_by is not None:
            clauses.append('stored_at <= ?')
            parameters.append(stored_by)
        where = (' WHERE ' + ' AND '.join(clauses)) if clauses else ''
        with self._lock:
            rows = self._read(
                'SELECT confirmation_id, content_sha256, payload, stored_at, policy_version '
                f'FROM confirmations{where} ORDER BY stored_at, rowid',
                parameters,
            )
        return [_verified_confirmation(*row) for row in rows]

    def confirmation_rejections(self) -> Sequence[ConfirmationRejection]:
        """Return the recorded refusals, oldest first."""
        with self._lock:
            rows = self._read(
                'SELECT trial_ref, confirmation_id, reason, detail, payload, rejected_at '
                'FROM confirmation_rejections ORDER BY rowid',
                (),
            )
        return [
            ConfirmationRejection(
                None if a is None else str(a),
                None if b is None else str(b),
                str(c),
                str(d),
                str(e),
                float(str(f)),
            )
            for a, b, c, d, e, f in rows
        ]

    # -- offline supervisory labels (05E C03) ----------------------------------------

    def submit_supervisory_label(self, label: SupervisoryLabel) -> InsertStatus:
        """
        Store one offline supervisory label of a stored experience, append-only.

        Return INSERTED, or ALREADY_STORED for the identical label. Raise
        SupervisionError for a label of an unknown experience, of another
        trial reference, or for a second, different label of the same
        experience (labels are never replaced).
        """
        payload = canonical_json(label.to_dict())
        digest = hashlib.sha256(payload.encode('utf-8')).hexdigest()
        with self._lock, self._transaction('supervisory-label'):
            row = self._db.execute(
                'SELECT trial_ref FROM experiences WHERE experience_id = ?',
                (label.experience_id,),
            ).fetchone()
            if row is None:
                raise SupervisionError(f'{label.experience_id} is not a stored experience')
            if row[0] != label.trial_ref:
                raise SupervisionError(f'{label.label_id} names another trial reference')
            stored = self._db.execute(
                'SELECT label_id FROM supervisory_labels WHERE experience_id = ?',
                (label.experience_id,),
            ).fetchone()
            if stored is not None:
                if stored[0] == label.label_id:
                    return InsertStatus.ALREADY_STORED
                raise SupervisionError(
                    f'{label.experience_id} already has the label {stored[0]}; '
                    'labels are never replaced'
                )
            outcome = label.supervisory_outcome
            self._db.execute(
                'INSERT INTO supervisory_labels (label_id, experience_id, trial_ref, '
                'label_source, criterion_version, supervisory_outcome, evaluation_valid, '
                'generated_at, stored_at, content_sha256, payload) '
                'VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                (
                    label.label_id,
                    label.experience_id,
                    label.trial_ref,
                    label.label_source,
                    label.criterion_version,
                    None if outcome is None else outcome.value,
                    int(label.evaluation_valid),
                    label.generated_at,
                    self._clock(),
                    digest,
                    payload,
                ),
            )
        return InsertStatus.INSERTED

    def supervisory_labels(self, stored_by: float | None = None) -> Sequence[StoredLabel]:
        """Return the stored supervisory labels, verified, in storage order (as of a time)."""
        where, parameters = (
            ('', []) if stored_by is None else (' WHERE stored_at <= ?', [stored_by])
        )
        with self._lock:
            rows = self._read(
                'SELECT label_id, content_sha256, payload, stored_at '
                f'FROM supervisory_labels{where} ORDER BY stored_at, rowid',
                parameters,
            )
        result = []
        for label_id, content_sha256, payload, stored_at in rows:
            text = str(payload)
            if hashlib.sha256(text.encode('utf-8')).hexdigest() != content_sha256:
                raise IntegrityError(f'supervisory label {label_id}: content hash mismatch')
            label = SupervisoryLabel.from_dict(json.loads(text))
            if label.label_id != label_id:
                raise IntegrityError(f'supervisory label {label_id}: id mismatch')
            result.append(StoredLabel(label, float(str(stored_at))))
        return result

    # -- the decision audit trail (05A C20) ------------------------------------------

    def record_decision(self, record: Mapping[str, object]) -> bool:
        """
        Store one memory decision's audit record (``advisor``) atomically.

        Return True if stored, False if the identical record was already
        stored; raise IntegrityError for other content under its reference.
        """
        try:
            reference = str(record['decision_ref'])
            trial_id = str(record['trial_id'])
            source = str(record['source'])
            query = record['query']
            config = record['config']
            assert isinstance(query, Mapping) and isinstance(config, Mapping)
            decision_time = float(str(query['decision_time']))
            config_sha256 = str(config['sha256'])
        except (KeyError, TypeError, ValueError, AssertionError) as error:
            raise StoreError(f'malformed decision record: {error!r}') from error
        if not reference.startswith('mdec-'):
            raise StoreError(f'decision reference {reference!r} is not an mdec- reference')
        payload = canonical_json(dict(record))
        digest = hashlib.sha256(payload.encode('utf-8')).hexdigest()
        with self._lock, self._transaction('decision'):
            row = self._db.execute(
                'SELECT content_sha256 FROM memory_decisions WHERE decision_ref = ?',
                (reference,),
            ).fetchone()
            if row is not None:
                if row[0] != digest:
                    raise IntegrityError(f'{reference} is stored with other content')
                return False
            self._db.execute(
                'INSERT INTO memory_decisions (decision_ref, trial_id, decision_time, source, '
                'selection_config_sha256, content_sha256, payload, stored_at) '
                'VALUES (?, ?, ?, ?, ?, ?, ?, ?)',
                (
                    reference,
                    trial_id,
                    decision_time,
                    source,
                    config_sha256,
                    digest,
                    payload,
                    self._clock(),
                ),
            )
        return True

    def link_execution(self, decision_ref: str, experience: Experience) -> bool:
        """
        Record that ``experience`` executed decision ``decision_ref`` (after the trial).

        Return True if linked, False if this link was already recorded; raise
        StoreError for an unknown decision or experience and IntegrityError
        for a decision already linked to another experience or a trial
        whose parameter source contradicts the decision.
        """
        selection = experience.parameter_selection
        with self._lock, self._transaction('link'):
            decided = self._db.execute(
                'SELECT source FROM memory_decisions WHERE decision_ref = ?', (decision_ref,)
            ).fetchone()
            if decided is None:
                raise StoreError(f'unknown decision {decision_ref}')
            stored = self._db.execute(
                'SELECT 1 FROM experiences WHERE experience_id = ?', (experience.experience_id,)
            ).fetchone()
            if stored is None:
                raise StoreError(f'{experience.experience_id} is not stored')
            if selection.source == 'memory' and (
                decided[0] != 'memory' or selection.decision_ref != decision_ref
            ):
                raise IntegrityError(
                    f'{experience.experience_id} took its parameters from another decision'
                )
            linked = self._db.execute(
                'SELECT experience_id FROM decision_executions WHERE decision_ref = ?',
                (decision_ref,),
            ).fetchone()
            if linked is not None:
                if linked[0] != experience.experience_id:
                    raise IntegrityError(f'{decision_ref} was executed by {linked[0]}')
                return False
            self._db.execute(
                'INSERT INTO decision_executions (decision_ref, experience_id, trial_ref, '
                'parameter_source, outcome_label, linked_at) VALUES (?, ?, ?, ?, ?, ?)',
                (
                    decision_ref,
                    experience.experience_id,
                    experience.trial_ref,
                    selection.source,
                    experience.outcome.label.value,
                    self._clock(),
                ),
            )
        return True

    def decisions(self, trial_id: str | None = None) -> Sequence[StoredDecision]:
        """Return every recorded decision, verified, oldest first."""
        where, parameters = ('WHERE d.trial_id = ?', (trial_id,)) if trial_id else ('', ())
        with self._lock:
            rows = self._read(
                'SELECT d.decision_ref, d.trial_id, d.decision_time, d.source, '
                'd.content_sha256, d.payload, d.stored_at, e.experience_id, e.trial_ref, '
                'e.parameter_source, e.outcome_label, e.linked_at FROM memory_decisions d '
                'LEFT JOIN decision_executions e ON e.decision_ref = d.decision_ref '
                f'{where} ORDER BY d.decision_time, d.rowid',
                parameters,
            )
        decisions = []
        for ref, trial, at, source, digest, payload, stored, exp, tref, psrc, label, when in rows:
            text = str(payload)
            if hashlib.sha256(text.encode('utf-8')).hexdigest() != digest:
                raise IntegrityError(f'{ref}: the stored decision does not match its hash')
            execution = (
                None
                if exp is None
                else {
                    'experience_id': exp,
                    'trial_ref': tref,
                    'parameter_source': psrc,
                    'outcome_label': label,
                    'linked_at': when,
                }
            )
            decisions.append(
                StoredDecision(
                    str(ref),
                    str(trial),
                    float(str(at)),
                    str(source),
                    json.loads(text),
                    float(str(stored)),
                    execution,
                )
            )
        return decisions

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


def _verified_confirmation(
    identifier: object, digest: object, payload: object, stored_at: object, policy: object
) -> StoredConfirmation:
    text = str(payload)
    if hashlib.sha256(text.encode('utf-8')).hexdigest() != digest:
        raise IntegrityError(f'{identifier}: the confirmation does not match its hash')
    try:
        confirmation = confirmation_from_dict(json.loads(text))
    except (ConfirmationError, json.JSONDecodeError) as error:
        raise IntegrityError(f'{identifier}: stored confirmation is invalid: {error}') from error
    if confirmation.confirmation_id != identifier:
        raise IntegrityError(f'{identifier}: the payload is not the stored confirmation')
    return StoredConfirmation(confirmation, float(str(stored_at)), str(policy))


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

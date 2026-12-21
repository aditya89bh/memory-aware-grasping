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
Freezing an experience history (05B C12).

A history is frozen once its collection and confirmation ingestion are
over and before any evaluation uses it. ``freeze`` checkpoints the
database into one file, writes a manifest beside it
(``<database>.frozen.json``, schema ``experience-history-freeze/1``) and
makes the file read-only. The manifest records:

- the database's SHA-256 and size;
- the collection configuration (its record and hash) and the software
  revision that froze it;
- per gripper and initial effort, the number of experiences and of each
  outcome evidence class and label as resolved from the stored
  confirmations (grasping_control.memory.outcome.resolve);
- every confirmation source with its count, its arrival times and the
  policy versions that accepted it, and the count of refusals;
- when it was frozen.

A frozen history receives nothing: confirmation ingestion refuses it
(grasping_control.memory.ingestion), and ``open_frozen`` verifies the
hash, then serves a **read-only** view from a private copy, so the frozen
file is never opened for writing. Evaluation outcomes therefore cannot
reach it.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
import stat
import tempfile
import time

from grasping_control.memory.experience import Experience
from grasping_control.memory.ingestion import freeze_manifest_path
from grasping_control.memory.outcome import resolve
from grasping_control.memory.sqlite_store import SqliteExperienceStore, StoredConfirmation
from grasping_control.memory.store import ExperienceFilter
from grasping_control.memory.supervision import StoredLabel

SCHEMA = 'experience-history-freeze/1'


class FrozenHistoryError(RuntimeError):
    """A frozen history was changed, or something tried to write to it."""


def file_sha256(path: Path) -> str:
    """Return the SHA-256 of a file's bytes."""
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def _effort_key(value: float | None) -> str:
    return 'unknown' if value is None else f'{value:g}'


def summarise(
    experiences: Sequence[Experience],
    confirmations: Sequence[StoredConfirmation],
    labels: Sequence[StoredLabel] = (),
) -> dict[str, object]:
    """
    Return the counts a freeze manifest records.

    With offline supervisory labels (05F C14), each cell also counts the
    supervisory outcomes (``supervised:success``, ``supervised:failure``,
    ``supervised:invalid``, ``supervised:unlabelled``), and the summary
    records the labels' count and a digest of their ids; a history without
    labels is summarised exactly as before.
    """
    by_label = {stored.label.experience_id: stored.label for stored in labels}
    by_trial: dict[str, list[StoredConfirmation]] = defaultdict(list)
    for stored in confirmations:
        by_trial[stored.confirmation.trial_ref].append(stored)
    cells: dict[str, dict[str, Counter[str]]] = defaultdict(lambda: defaultdict(Counter))
    for experience in experiences:
        trial = [s.confirmation for s in by_trial.get(experience.trial_ref, [])]
        resolution = resolve(experience, trial)
        cell = cells[experience.hardware.gripper_id][
            _effort_key(experience.initial_parameters.effort)
        ]
        cell['experiences'] += 1
        cell[f'class:{resolution.evidence_class.value}'] += 1
        cell[f'label:{resolution.label.value}'] += 1
        if labels:
            label = by_label.get(experience.experience_id)
            outcome = (
                'unlabelled'
                if label is None
                else label.supervisory_outcome.value
                if label.supervisory_outcome is not None
                else 'invalid'
            )
            cell[f'supervised:{outcome}'] += 1
    sources: dict[str, dict[str, object]] = {}
    for stored in confirmations:
        confirmation = stored.confirmation
        entry = sources.setdefault(
            confirmation.source_id,
            {'kind': confirmation.kind.value, 'count': 0, 'arrivals': [], 'policies': []},
        )
        entry['count'] = int(str(entry['count'])) + 1
        arrivals = entry['arrivals']
        policies = entry['policies']
        assert isinstance(arrivals, list) and isinstance(policies, list)
        arrivals.append(
            {
                'confirmation_id': confirmation.confirmation_id,
                'observed_at': confirmation.observed_at,
                'received_at': confirmation.received_at,
                'stored_at': stored.stored_at,
            }
        )
        if stored.policy_version not in policies:
            policies.append(stored.policy_version)
    return {
        'experiences': len(experiences),
        'cells': {
            gripper: {effort: dict(sorted(c.items())) for effort, c in sorted(efforts.items())}
            for gripper, efforts in sorted(cells.items())
        },
        'confirmation_sources': dict(sorted(sources.items())),
        'confirmations': len(confirmations),
        **({'supervision': _supervision(labels)} if labels else {}),
    }


def _supervision(labels: Sequence[StoredLabel]) -> dict[str, object]:
    ids = sorted(stored.label.label_id for stored in labels)
    sources = sorted({stored.label.label_source for stored in labels})
    criteria = sorted({stored.label.criterion_version for stored in labels})
    return {
        'labels': len(labels),
        'usable': sum(stored.label.usable for stored in labels),
        'label_ids_sha256': hashlib.sha256('\n'.join(ids).encode('utf-8')).hexdigest(),
        'label_sources': sources,
        'criterion_versions': criteria,
        'last_stored_at': max(stored.stored_at for stored in labels),
        'hardware_observations': sum(stored.label.hardware_observation for stored in labels),
    }


def _checkpoint(database: Path) -> None:
    """Fold the write-ahead log into the database file, so its bytes are the history."""
    connection = sqlite3.connect(str(database))
    try:
        connection.execute('PRAGMA wal_checkpoint(TRUNCATE)')
        connection.execute('PRAGMA journal_mode=DELETE')
    finally:
        connection.close()


def freeze(
    database: Path,
    collection: Mapping[str, object],
    revision: Mapping[str, object],
    clock: Callable[[], float] = time.time,
) -> dict[str, object]:
    """
    Freeze the history in ``database``; return the manifest written beside it.

    ``collection`` is the collection configuration's record (with its
    hash), ``revision`` the software revision that collected and froze it.
    Refuse a database that is already frozen.
    """
    manifest_path = freeze_manifest_path(database)
    if manifest_path.exists():
        raise FrozenHistoryError(f'{database} is already frozen')
    with SqliteExperienceStore(database) as store:
        experiences = list(store.find(ExperienceFilter()))
        confirmations = list(store.confirmations())
        labels = list(store.supervisory_labels())
        refusals = len(store.confirmation_rejections())
        schema = store.db_schema_version
    _checkpoint(database)
    for leftover in ('-wal', '-shm'):
        database.with_name(database.name + leftover).unlink(missing_ok=True)
    manifest: dict[str, object] = {
        'schema': SCHEMA,
        'database': database.name,
        'sha256': file_sha256(database),
        'size_bytes': database.stat().st_size,
        'db_schema_version': schema,
        'collection': dict(collection),
        'software_revision': dict(revision),
        'frozen_at': clock(),
        'summary': summarise(experiences, confirmations, labels),
        'confirmation_refusals': refusals,
        'evaluation_outcomes': 'none: a frozen history receives nothing',
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n')
    database.chmod(stat.S_IRUSR | stat.S_IRGRP | stat.S_IROTH)
    return manifest


def is_frozen(database: Path) -> bool:
    """Return whether ``database`` has a freeze manifest."""
    return freeze_manifest_path(database).exists()


def load_manifest(database: Path) -> dict[str, object]:
    """Return the freeze manifest of ``database``."""
    path = freeze_manifest_path(database)
    if not path.exists():
        raise FrozenHistoryError(f'{database} is not frozen')
    manifest = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(manifest, dict) or manifest.get('schema') != SCHEMA:
        raise FrozenHistoryError(f'{path}: schema must be {SCHEMA}')
    return manifest


def verify(database: Path) -> dict[str, object]:
    """Return the manifest if the database still has its frozen bytes; raise otherwise."""
    manifest = load_manifest(database)
    actual = file_sha256(database)
    if actual != manifest['sha256']:
        raise FrozenHistoryError(
            f'{database} changed since it was frozen: {actual} != {manifest["sha256"]}'
        )
    for leftover in ('-wal', '-shm'):
        if database.with_name(database.name + leftover).exists():
            raise FrozenHistoryError(
                f'{database} has a {leftover} file: it was opened for writing'
            )
    return manifest


@dataclass
class FrozenHistory:
    """A read-only view of a frozen history (a verified private copy)."""

    manifest: Mapping[str, object]
    _store: SqliteExperienceStore
    _directory: tempfile.TemporaryDirectory[str]

    @property
    def sha256(self) -> str:
        """Return the frozen database's SHA-256."""
        return str(self.manifest['sha256'])

    def find(self, selection: ExperienceFilter) -> Sequence[Experience]:
        """Return the stored experiences ``selection`` matches."""
        return self._store.find(selection)

    def find_as_of(
        self, selection: ExperienceFilter, stored_by: float
    ) -> Sequence[tuple[Experience, float]]:
        """Return the experiences ``selection`` matches as stored by ``stored_by``."""
        return self._store.find_as_of(selection, stored_by)

    def count_stored_after(self, selection: ExperienceFilter, stored_after: float) -> int:
        """Return how many matching experiences were stored after ``stored_after``."""
        return self._store.count_stored_after(selection, stored_after)

    def count(self, selection: ExperienceFilter) -> int:
        """Return how many stored experiences ``selection`` matches."""
        return self._store.count(selection)

    def get(self, experience_id: str) -> Experience | None:
        """Return one stored experience."""
        return self._store.get(experience_id)

    def confirmations(
        self, trial_ref: str | None = None, stored_by: float | None = None
    ) -> Sequence[StoredConfirmation]:
        """Return the stored confirmations."""
        return self._store.confirmations(trial_ref, stored_by)

    def supervisory_labels(self, stored_by: float | None = None) -> Sequence[StoredLabel]:
        """Return the stored offline supervisory labels (read-only)."""
        return self._store.supervisory_labels(stored_by)

    def submit_supervisory_label(self, label: object) -> None:
        """Refuse: a frozen history receives no label."""
        raise FrozenHistoryError('a frozen history receives no supervisory label')

    def insert(self, experience: Experience) -> None:
        """Refuse: a frozen history receives no experience."""
        raise FrozenHistoryError('a frozen history receives no experience')

    def submit_confirmation(self, submitted: object) -> None:
        """Refuse: a frozen history receives no confirmation or evaluation outcome."""
        raise FrozenHistoryError('a frozen history receives no confirmation')

    def close(self) -> None:
        """Close the view and remove its private copy."""
        self._store.close()
        self._directory.cleanup()

    def __enter__(self) -> FrozenHistory:
        """Return the view."""
        return self

    def __exit__(self, *_exc: object) -> None:
        """Close the view."""
        self.close()


def open_frozen(database: Path) -> FrozenHistory:
    """Verify ``database`` against its manifest and return a read-only view of it."""
    manifest = verify(database)
    directory = tempfile.TemporaryDirectory(prefix='frozen-history-')
    copy = Path(directory.name) / database.name
    shutil.copyfile(database, copy)
    if file_sha256(copy) != manifest['sha256']:
        directory.cleanup()
        raise FrozenHistoryError(f'{database} changed while it was copied')
    return FrozenHistory(manifest, SqliteExperienceStore(copy), directory)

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
Independent confirmation ingestion (05B C11).

Confirmations reach an experience database only through this path, never
from the trial that produced the experience: a file of
``outcome-confirmation/1`` records from one source is submitted to the
store under an **explicit** confirmation policy file naming the sources it
authorises (``confirmation-policy-file/1``; none by default). Every
submission is stamped with its arrival time (when it reached the
application, never earlier than its observation) and its receipt,
accepted or refused with the store's reason, is logged.

A frozen history (``freeze``, C12) receives nothing: ingestion refuses it
before opening the database.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass
import json
from pathlib import Path
import time

from grasping_control.memory.confirmation import ConfirmationPolicy
from grasping_control.memory.sqlite_store import SqliteExperienceStore
import yaml

POLICY_SCHEMA = 'confirmation-policy-file/1'


FREEZE_SUFFIX = '.frozen.json'


def freeze_manifest_path(database: Path) -> Path:
    """Return where a frozen history's manifest lies: beside its database."""
    return database.with_name(database.name + FREEZE_SUFFIX)


def has_freeze_manifest(database: Path) -> bool:
    """Return whether ``database`` was frozen (its manifest exists)."""
    return freeze_manifest_path(database).exists()


class IngestionError(ValueError):
    """A policy file or a database that ingestion must not use."""


def load_policy(path: Path) -> ConfirmationPolicy:
    """Return the confirmation policy of an explicit policy file."""
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('schema') != POLICY_SCHEMA:
        raise IngestionError(f'{path}: schema must be {POLICY_SCHEMA}')
    if data.get('accept_synthetic'):
        raise IngestionError('a history never accepts synthetic confirmations')
    unknown = set(data) - {'schema', 'version', 'operators', 'tasks', 'accept_synthetic', 'note'}
    if unknown:
        raise IngestionError(f'{path}: unknown fields {sorted(unknown)}')
    return ConfirmationPolicy(
        operators=frozenset(str(s) for s in data.get('operators') or ()),
        tasks=frozenset(str(s) for s in data.get('tasks') or ()),
        accept_synthetic=False,
        version=f'{POLICY_SCHEMA}:{data.get("version", "unversioned")}',
    )


@dataclass(frozen=True)
class IngestionReport:
    """What one ingestion did."""

    database: str
    policy: str
    receipts: Mapping[str, int]
    log: str


def ingest(
    database: Path,
    confirmations: Iterable[Mapping[str, object]],
    policy: ConfirmationPolicy | None = None,
    log: Path | None = None,
    clock: Callable[[], float] = time.time,
    frozen: Callable[[Path], bool] | None = None,
) -> IngestionReport:
    """
    Submit ``confirmations`` to ``database``; log and return every receipt.

    ``policy`` defaults to the store's default, which authorises no source.
    ``frozen`` tells whether a database is a frozen history (default: it
    has a freeze manifest beside it); a frozen one is refused.
    """
    if (frozen or has_freeze_manifest)(database):
        raise IngestionError(f'{database} is a frozen history: it receives nothing')
    policy = policy or ConfirmationPolicy()
    log = log or database.with_name('ingestion.jsonl')
    receipts: Counter[str] = Counter()
    store = SqliteExperienceStore(database, clock=clock, confirmation_policy=policy)
    try:
        with log.open('a', encoding='utf-8') as stream:
            for submitted in confirmations:
                record = dict(submitted)
                arrived = clock()
                observed = record.get('observed_at')
                observed_at = float(observed) if isinstance(observed, (int, float)) else arrived
                record['received_at'] = max(arrived, observed_at)
                receipt = store.submit_confirmation(record)
                receipts[receipt.status.value] += 1
                row = {
                    'arrived_at': record['received_at'],
                    'source_id': record.get('source_id'),
                    'trial_ref': record.get('trial_ref'),
                    'confirmation_id': receipt.confirmation_id,
                    'status': receipt.status.value,
                    'reason': receipt.reason,
                    'detail': receipt.detail,
                    'policy': policy.version,
                }
                stream.write(json.dumps(row, sort_keys=True) + '\n')
    finally:
        store.close()
    return IngestionReport(str(database), policy.version, dict(receipts), str(log))


def read_confirmations(path: Path) -> list[dict[str, object]]:
    """Return the confirmation records of a JSON-lines file."""
    return [
        json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()
    ]

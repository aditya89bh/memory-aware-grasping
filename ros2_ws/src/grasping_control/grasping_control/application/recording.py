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
Diagnostic trial records: JSON and JSON Lines, written and never read back.

One line per trial (``RECORD_SCHEMA``) with the trial and command IDs, the
gripper and backend, the profile and its version, the declared task
context, every command as requested, resolved and sent (native), the
results, the observation series of the window, the duration, errors and
retries, the outcome with the evidence it was classified from, and the
software and configuration provenance (``run_metadata``).

These are diagnostic data. Nothing in the application reads them: there
is no retrieval, no learning and no memory. Evaluator labels are never in
them; an evaluator writes its own records (grasping_simulation.evaluation),
joined by trial ID only afterwards.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
import dataclasses
from enum import Enum
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import subprocess
from typing import IO

from grasping_control.application.policy import PolicyTrial
from grasping_control.application.records import ObservationSnapshot

# /2 (04B C12): adds 'policy', the policy's own execution record.
# /3 (05A C01): adds 'declarations', the task's structured declarations.
RECORD_SCHEMA = 'conventional-grasp-record/3'


def to_json_value(value: object) -> object:
    """Return ``value`` as JSON data (dataclasses, enums, mappings, sequences)."""
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if value is None or isinstance(value, str | int | bool):
        return value
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {f.name: to_json_value(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, Mapping):
        return {str(k): to_json_value(v) for k, v in value.items()}
    if isinstance(value, list | tuple | set | frozenset):
        return [to_json_value(v) for v in value]
    raise TypeError(f'cannot record a {type(value).__name__}')


def observation_series(snapshots: Iterable[ObservationSnapshot]) -> list[dict[str, object]]:
    """Return the aperture series of ``snapshots`` (stamp, value, status, age)."""
    series: list[dict[str, object]] = []
    for snapshot in snapshots:
        reading = snapshot.observation['aperture']
        series.append(
            {
                'stamp': snapshot.observation.stamp,
                'clock': snapshot.clock,
                'received_monotonic': snapshot.received.monotonic,
                'aperture_m': reading.value,
                'status': reading.status.value,
                'age_s': snapshot.observation.age,
            }
        )
    return series


def trial_record(
    trial: PolicyTrial, metadata: Mapping[str, object] | None = None
) -> dict[str, object]:
    """Return the JSON record of ``trial`` with the run ``metadata``."""
    record = trial.record
    commands = []
    for result in record.results:
        resolved = result.resolved
        commands.append(
            {
                'command_id': result.command_id,
                'operation': result.request.operation.value,
                'requested': to_json_value(result.request),
                'resolved': None
                if resolved is None
                else {
                    'aperture_m': resolved.aperture_m,
                    'speed': to_json_value(resolved.speed),
                    'effort': to_json_value(resolved.effort),
                    'timeout_s': resolved.timeout_s,
                    'defaults_applied': to_json_value(resolved.defaults_applied),
                },
                'native': None if resolved is None else to_json_value(resolved.native),
                'result': {
                    f.name: to_json_value(getattr(result, f.name))
                    for f in dataclasses.fields(result)
                    if f.name not in ('request', 'resolved')
                },
            }
        )
    return {
        'schema': RECORD_SCHEMA,
        'diagnostic_only': True,
        'trial_id': record.trial_id,
        'gripper_id': record.gripper_id,
        'backend_id': record.backend_id,
        'profile_id': record.profile_id,
        'profile_version': record.profile_version,
        'task_context': dict(record.task_context),
        'declarations': to_json_value(record.declarations),
        'selection': None if trial.selection is None else trial.selection.to_record(),
        'command_ids': list(record.command_ids),
        'commands': commands,
        'observations': observation_series(trial.snapshots),
        'started': to_json_value(record.started),
        'finished': to_json_value(record.finished),
        'duration_s': record.duration_s,
        'retries': record.retries,
        'errors': list(record.errors),
        'outcome': to_json_value(record.outcome),
        'evidence': to_json_value(trial.evidence),
        'provenance': dict(record.provenance),
        'policy': dict(trial.policy_record()),
        'run': dict(metadata or {}),
    }


def file_sha256(path: Path) -> str:
    """Return the SHA-256 of a file's bytes."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run_metadata(
    config_files: Iterable[Path] = (),
    seed: int | None = None,
    repository: Path | None = None,
    extra: Mapping[str, str] | None = None,
) -> dict[str, object]:
    """Return reproducibility metadata: software, configuration hashes, seed."""
    return {
        'git_commit': _git_commit(repository),
        'python': platform.python_version(),
        'ros_distro': os.environ.get('ROS_DISTRO', ''),
        'config_sha256': {str(p): file_sha256(p) for p in config_files},
        'seed': seed,
        **(extra or {}),
    }


def _git_commit(repository: Path | None) -> str:
    """Return the checked-out commit, or 'unknown' (never fails a trial)."""
    if repository is None:
        return 'unknown'
    try:
        out = subprocess.run(
            ['git', '-C', str(repository), 'rev-parse', 'HEAD'],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=True,
        )
    except (OSError, subprocess.SubprocessError):
        return 'unknown'
    return out.stdout.strip() or 'unknown'


class TrialRecorder:
    """Appends trial records to a JSON Lines file (write-only)."""

    def __init__(self, path: Path, metadata: Mapping[str, object] | None = None) -> None:
        """Append to ``path`` (created with its directory if needed)."""
        self.path = path
        self.metadata = dict(metadata or {})
        path.parent.mkdir(parents=True, exist_ok=True)

    def write(self, trial: PolicyTrial) -> dict[str, object]:
        """Append ``trial``'s record as one line; return it."""
        record = trial_record(trial, self.metadata)
        with self.path.open('a', encoding='utf-8') as stream:
            _write_line(stream, record)
        return record


def _write_line(stream: IO[str], record: Mapping[str, object]) -> None:
    stream.write(json.dumps(record, sort_keys=True, allow_nan=False) + '\n')
    stream.flush()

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

"""Independent confirmation ingestion (05B C11): policy files, receipts, frozen refusal."""

from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_record, SIMULATION
from grasping_control.memory import ingestion
from grasping_control.memory.experience import Experience
from grasping_control.memory.history import finished_by
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
import pytest

POLICY_TEXT = """schema: confirmation-policy-file/1
version: test-1
operators: ['operator:test_station']
tasks: []
"""


def _recorded(path: Path) -> list[Experience]:
    with SqliteExperienceStore(path) as store:
        recorder = ExperienceRecorder(store, SIMULATION)
        assert recorder.record(adaptive_record('franka_hand')).status == 'inserted'
        return list(store.find(ExperienceFilter()))


def _unit_record(experience: Experience) -> dict[str, object]:
    """Return a non-synthetic record shape for the code path only (temporary test database)."""
    confirmation = replace(
        synthetic_confirmation(experience), synthetic=False, note='unit-test record shape'
    )
    return confirmation.to_dict()


def _log(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


@pytest.fixture
def database(tmp_path: Path) -> tuple[Path, list[Experience]]:
    path = tmp_path / 'franka_hand' / 'experience.sqlite'
    path.parent.mkdir()
    return path, _recorded(path)


def test_the_default_policy_refuses_every_source(
    database: tuple[Path, list[Experience]],
) -> None:
    path, found = database
    clock = finished_by(found[0]) + 100.0
    report = ingestion.ingest(path, [_unit_record(found[0])], clock=lambda: clock)
    assert report.receipts == {'rejected': 1}
    (row,) = _log(Path(report.log))
    assert row['status'] == 'rejected' and 'not authorised' in str(row['detail'])


def test_an_authorised_source_is_stored_with_its_arrival_time(
    database: tuple[Path, list[Experience]], tmp_path: Path
) -> None:
    path, found = database
    policy_file = tmp_path / 'policy.yaml'
    policy_file.write_text(POLICY_TEXT, encoding='utf-8')
    policy = ingestion.load_policy(policy_file)
    arrival = finished_by(found[0]) + 500.0
    report = ingestion.ingest(path, [_unit_record(found[0])], policy, clock=lambda: arrival)
    assert report.receipts == {'stored': 1}
    assert report.policy == 'confirmation-policy-file/1:test-1'
    (row,) = _log(Path(report.log))
    assert row['arrived_at'] == arrival and row['source_id'] == 'operator:test_station'
    again = ingestion.ingest(path, [_unit_record(found[0])], policy, clock=lambda: arrival)
    assert again.receipts == {'already_stored': 1}


def test_synthetic_confirmations_are_refused(
    database: tuple[Path, list[Experience]], tmp_path: Path
) -> None:
    path, found = database
    policy_file = tmp_path / 'policy.yaml'
    policy_file.write_text(POLICY_TEXT, encoding='utf-8')
    report = ingestion.ingest(
        path,
        [synthetic_confirmation(found[0]).to_dict()],
        ingestion.load_policy(policy_file),
        clock=lambda: finished_by(found[0]) + 100.0,
    )
    assert report.receipts == {'rejected': 1}


@pytest.mark.parametrize(
    'text',
    [
        'schema: other/1\n',
        POLICY_TEXT + 'accept_synthetic: true\n',
        POLICY_TEXT + 'evaluator: true\n',
    ],
)
def test_invalid_policy_files_are_refused(tmp_path: Path, text: str) -> None:
    policy_file = tmp_path / 'policy.yaml'
    policy_file.write_text(text, encoding='utf-8')
    with pytest.raises(ingestion.IngestionError):
        ingestion.load_policy(policy_file)


def test_a_frozen_history_receives_nothing(database: tuple[Path, list[Experience]]) -> None:
    path, found = database
    ingestion.freeze_manifest_path(path).write_text('{}', encoding='utf-8')
    before = path.read_bytes()
    with pytest.raises(ingestion.IngestionError, match='frozen'):
        ingestion.ingest(path, [_unit_record(found[0])])
    assert path.read_bytes() == before
    assert not path.with_name('ingestion.jsonl').exists()

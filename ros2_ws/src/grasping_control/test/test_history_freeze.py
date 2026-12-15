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

"""Freezing an experience history (05B C12): manifest, read-only view, refusals."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_record, SIMULATION
from grasping_control.memory import freeze, ingestion
from grasping_control.memory.confirmation import ConfirmationPolicy
from grasping_control.memory.history import finished_by
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
from memory_fixtures import supervisory
import pytest

COLLECTION = {'schema': 'experience-collection-config/1', 'version': '1.0.0', 'sha256': 'abc'}
REVISION = {'commit': '0' * 40, 'tree_modified': False}
TEST_POLICY = ConfirmationPolicy(
    operators=frozenset({'operator:test_station'}), accept_synthetic=True
)


@pytest.fixture
def database(tmp_path: Path) -> Path:
    """Return a history of three recorded trials, one confirmed (synthetic, test policy)."""
    path = tmp_path / 'franka_hand' / 'experience.sqlite'
    path.parent.mkdir()
    records = [adaptive_record('franka_hand', repetition=r) for r in range(3)]
    with SqliteExperienceStore(path) as store:
        recorder = ExperienceRecorder(store, SIMULATION)
        for record in records:
            assert recorder.record(record).status == 'inserted'
        first = store.find(ExperienceFilter())[0]
    late = finished_by(first) + 60.0
    with SqliteExperienceStore(path, clock=lambda: late, confirmation_policy=TEST_POLICY) as store:
        receipt = store.submit_confirmation(synthetic_confirmation(first))
        assert receipt.status.value == 'stored'
    return path


def _frozen(database: Path) -> dict[str, object]:
    return freeze.freeze(database, COLLECTION, REVISION, clock=lambda: 1.0e9)


def test_the_manifest_records_hash_configuration_counts_and_sources(database: Path) -> None:
    manifest = _frozen(database)
    assert manifest['schema'] == freeze.SCHEMA
    assert manifest['sha256'] == freeze.file_sha256(database)
    assert manifest['collection'] == COLLECTION
    assert manifest['software_revision'] == REVISION
    summary = manifest['summary']
    assert isinstance(summary, dict)
    assert summary['experiences'] == 3 and summary['confirmations'] == 1
    cells = summary['cells']
    assert isinstance(cells, dict)
    (cell,) = cells['franka_hand'].values()
    assert cell['experiences'] == 3
    assert sum(v for k, v in cell.items() if k.startswith('class:')) == 3
    assert cell['class:confirmed_success'] == 1
    source = summary['confirmation_sources']['operator:test_station']
    assert source['count'] == 1 and len(source['arrivals']) == 1
    assert source['arrivals'][0]['received_at'] is not None
    assert freeze.load_manifest(database) == manifest


def test_the_frozen_file_is_read_only_and_alone(database: Path) -> None:
    _frozen(database)
    assert not database.stat().st_mode & 0o222
    assert not database.with_name(database.name + '-wal').exists()
    assert freeze.verify(database)['sha256'] == freeze.file_sha256(database)


def test_the_read_only_view_serves_the_history_and_refuses_writes(database: Path) -> None:
    manifest = _frozen(database)
    with freeze.open_frozen(database) as history:
        assert history.sha256 == manifest['sha256']
        found = history.find(ExperienceFilter())
        assert len(found) == 3 and len(history.confirmations()) == 1
        with pytest.raises(freeze.FrozenHistoryError):
            history.insert(found[0])
        with pytest.raises(freeze.FrozenHistoryError):
            history.submit_confirmation(synthetic_confirmation(found[0]).to_dict())
    assert freeze.file_sha256(database) == manifest['sha256']
    freeze.verify(database)


def test_ingestion_refuses_a_frozen_history(database: Path) -> None:
    _frozen(database)
    with freeze.open_frozen(database) as history:
        experience = history.find(ExperienceFilter())[1]
    record = replace(synthetic_confirmation(experience), synthetic=False, note='unit-test shape')
    with pytest.raises(ingestion.IngestionError, match='frozen'):
        ingestion.ingest(database, [record.to_dict()], TEST_POLICY)
    freeze.verify(database)


def test_a_changed_history_fails_verification(database: Path) -> None:
    _frozen(database)
    database.chmod(0o644)
    with database.open('ab') as stream:
        stream.write(b'\0')
    with pytest.raises(freeze.FrozenHistoryError, match='changed'):
        freeze.open_frozen(database)


def test_a_history_is_frozen_once(database: Path) -> None:
    _frozen(database)
    with pytest.raises(freeze.FrozenHistoryError, match='already'):
        _frozen(database)


def test_an_unfrozen_history_has_no_manifest(database: Path) -> None:
    assert not freeze.is_frozen(database)
    with pytest.raises(freeze.FrozenHistoryError, match='not frozen'):
        freeze.verify(database)


# -- a frozen history as the memory's source (05B C14) ------------------------------


def test_a_frozen_history_serves_the_advisor_and_stays_unchanged(tmp_path: Path) -> None:
    """Recommend from a frozen history (synthetic fixtures); decisions go elsewhere."""
    from grasping_control.memory.advisor import MemoryAdvisor
    from grasping_control.memory.history import finished_by as _finished
    from memory_fixtures import baseline, confirmed, FROZEN, SELECTION, SUCCESS, trial
    from test_memory_aware_controller import _task
    from test_memory_recommendation import _store

    effort = baseline('franka_hand').parameters.initial_effort * 1.1  # type: ignore[operator]
    trials = [trial(n, 'franka_hand', effort=effort) for n in (1, 2, 3)]
    path = tmp_path / 'franka_hand' / 'experience.sqlite'
    path.parent.mkdir()
    _store(path, [(t, confirmed(t, SUCCESS)) for t in trials]).close()
    manifest = _frozen(path)

    class Decisions:
        def __init__(self) -> None:
            self.records: list[object] = []

        def record_decision(self, record: object) -> bool:
            self.records.append(record)
            return True

    decisions = Decisions()
    with freeze.open_frozen(path) as history:
        latest = max(_finished(e) for e in history.find(ExperienceFilter()))
        advisor = MemoryAdvisor(
            history,
            SELECTION,
            FROZEN,
            'franka_hand',
            'trajectory',
            clock=lambda: latest + 3600.0,
            log=decisions,
        )
        advice = advisor.advise(_task())
    assert advice.source == 'memory' and advice.parameters is not None
    assert advice.parameters.initial_effort == effort
    assert len(decisions.records) == 1
    assert freeze.verify(path)['sha256'] == manifest['sha256']


def test_a_history_without_labels_has_no_supervision_summary(database: Path) -> None:
    summary = _frozen(database)['summary']
    assert isinstance(summary, dict) and 'supervision' not in summary
    (cell,) = summary['cells']['franka_hand'].values()
    assert not any(k.startswith('supervised:') for k in cell)


def test_the_manifest_summarises_supervisory_labels(database: Path) -> None:
    with SqliteExperienceStore(database) as store:
        experiences = list(store.find(ExperienceFilter()))
        for experience, classification in zip(
            experiences, ('retained', 'invalid_evaluation'), strict=False
        ):
            store.submit_supervisory_label(supervisory(experience, classification))
    manifest = _frozen(database)
    summary = manifest['summary']
    assert isinstance(summary, dict)
    supervision = summary['supervision']
    assert supervision['labels'] == 2 and supervision['usable'] == 1
    assert supervision['hardware_observations'] == 0
    assert supervision['criterion_versions'] == ['evaluator-retention/2']
    (cell,) = summary['cells']['franka_hand'].values()
    assert (cell['supervised:success'], cell['supervised:invalid']) == (1, 1)
    assert cell['supervised:unlabelled'] == 1
    with freeze.open_frozen(database) as view:
        assert len(view.supervisory_labels()) == 2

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

"""Experience recording through the whole pipeline (04C C37-C38)."""

from __future__ import annotations

import ast
from pathlib import Path
import sqlite3
from typing import Any

from experience_fixtures import adaptive_record, conventional_record, METADATA, SIMULATION
from grasping_control.application.adaptive import AdaptiveTrial
from grasping_control.application.recording import trial_record, TrialRecorder
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
import pytest
from test_adaptive_controller import _adaptive
from test_experience_conversion import LEAKS

PACKAGE = Path(__file__).resolve().parents[1] / 'grasping_control'
GRIPPERS = pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])


def _decisions(trial: AdaptiveTrial) -> list[tuple[object, ...]]:
    """Return what the controller decided and did, without host times."""
    record: dict[str, Any] = trial.policy_record()
    decisions = [
        (d['kind'], d['state'], d['reason'], str(d['observation'])) for d in record['decisions']
    ]
    transitions = [(t['from'], t['to'], t['reason']) for t in record['transitions']]
    adjustments = [(a['requested_effort'], a['code']) for a in record['adjustments']]
    ending = [(record['final_effort'], record['termination'], record['final_state'])]
    return [*decisions, *transitions, *adjustments, *ending]


@GRIPPERS
def test_recording_does_not_change_decisions(name: str, tmp_path: Path) -> None:
    def run(recording: bool) -> list[list[tuple[object, ...]]]:
        store = SqliteExperienceStore(tmp_path / f'{recording}.db') if recording else None
        recorder = ExperienceRecorder(store, SIMULATION) if store is not None else None
        decided = []
        for index in range(3):  # later trials run with earlier experiences stored
            trial = _adaptive(name).run(object_category='medium', trial_id=f'trial-{index}')
            decided.append(_decisions(trial))
            if recorder is not None:
                assert recorder.record(trial_record(trial, METADATA)).status == 'inserted'
        if store is not None:
            assert store.count(ExperienceFilter()) == 3
            store.close()
        return decided

    assert run(recording=True) == run(recording=False)


def test_no_controller_module_reads_the_memory() -> None:
    readers = []
    for path in sorted(PACKAGE.rglob('*.py')):
        if 'memory' in path.parts:
            continue
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            names = (
                [node.module or '']
                if isinstance(node, ast.ImportFrom)
                else [a.name for a in node.names]
                if isinstance(node, ast.Import)
                else []
            )
            if any(n.startswith('grasping_control.memory') for n in names):
                readers.append(path.relative_to(PACKAGE).as_posix())
    # Only the node writes experiences (optional, after each trial).
    assert sorted(set(readers)) == ['application/node.py']


def test_the_memory_never_imports_a_controller_or_the_simulator() -> None:
    for path in sorted((PACKAGE / 'memory').glob('*.py')):
        source = path.read_text(encoding='utf-8')
        for forbidden in (
            'application.adaptive',
            'application.conventional',
            'grasping_simulation',
        ):
            assert forbidden not in source, (path.name, forbidden)


def test_the_database_holds_no_evaluator_or_scenario_information(tmp_path: Path) -> None:
    path = tmp_path / 'experiences.db'
    with SqliteExperienceStore(path) as store:
        recorder = ExperienceRecorder(store, SIMULATION)
        for record in (
            adaptive_record('franka_hand'),
            adaptive_record('robotiq_2f85', 'small'),
            conventional_record(),
        ):
            assert recorder.record(record).status == 'inserted'
    with sqlite3.connect(path) as raw:
        dump = '\n'.join(raw.iterdump())
    for word in LEAKS:
        assert word not in dump, word


def test_a_trial_record_file_and_the_store_agree(tmp_path: Path) -> None:
    trial = _adaptive('franka_hand').run(object_category='medium', trial_id='trial-a')
    line = TrialRecorder(tmp_path / 'trials.jsonl', METADATA).write(trial)
    with SqliteExperienceStore(tmp_path / 'experiences.db') as store:
        report = ExperienceRecorder(store, SIMULATION).record(line)
        stored = store.get(report.experience_id)
    assert stored is not None
    assert stored.final_parameters.effort == trial.final_effort
    assert stored.outcome.label.value == line['outcome']['label']  # type: ignore[index]
    assert stored.execution.termination == trial.policy_record()['termination']


def test_recording_failures_are_reported_never_raised(tmp_path: Path) -> None:
    messages: list[str] = []
    store = SqliteExperienceStore(tmp_path / 'experiences.db')
    recorder = ExperienceRecorder(store, SIMULATION, messages.append)
    broken = adaptive_record()
    del broken['commands']
    assert recorder.record(broken).status == 'not_recorded'
    record = adaptive_record()
    assert recorder.record(record).status == 'inserted'
    assert recorder.record(record).status == 'already_stored'
    store.close()
    report = recorder.record(adaptive_record(repetition=1))  # the store is closed
    assert report.status == 'not_recorded' and report.reason
    assert len(messages) == 2


def test_recording_does_not_modify_the_trial_record(tmp_path: Path) -> None:
    record = adaptive_record()
    before = repr(record)
    with SqliteExperienceStore(tmp_path / 'experiences.db') as store:
        ExperienceRecorder(store, SIMULATION).record(record)
    assert repr(record) == before

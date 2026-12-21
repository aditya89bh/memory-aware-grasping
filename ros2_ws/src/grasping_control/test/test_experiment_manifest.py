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


"""The immutable experiment manifest of E1 and E2 (05F C14), on a synthetic repository."""

from __future__ import annotations

from dataclasses import replace
import gzip
import json
from pathlib import Path
import shutil
import stat
import subprocess

from experience_fixtures import adaptive_record, SIMULATION
from grasping_control.memory import freeze
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from offline_tools import experiment
from offline_tools import experiment_manifest as manifest
import pytest

COLLECTION = {'schema': 'experience-collection-config/1', 'version': '1.0.0', 'sha256': 'abc'}
REVISION = {'commit': '0' * 40, 'tree_modified': False}


def _git(repository: Path, *args: str) -> None:
    subprocess.run(['git', *args], cwd=repository, check=True, capture_output=True)


def _commit(repository: Path, message: str) -> None:
    _git(repository, 'add', '-A')
    _git(
        repository,
        '-c',
        'user.name=test',
        '-c',
        'user.email=test@example.invalid',
        'commit',
        '-q',
        '-m',
        message,
    )


@pytest.fixture
def repository(tmp_path: Path) -> Path:
    """Return a committed synthetic repository holding every frozen input."""
    root = tmp_path / 'repository'
    for path in manifest.CONFIGURATION.values():
        (root / path).parent.mkdir(parents=True, exist_ok=True)
        (root / path).write_text(f'{path.name}: 1\n')
    for tree in manifest.CODE_TREES:
        (root / tree).mkdir(parents=True, exist_ok=True)
        (root / tree / 'code.py').write_text(f'# {tree}\n')
    (root / '.gitignore').write_text('*.sqlite\n')
    for gripper in manifest.GRIPPERS:
        directory = root / manifest.COLLECTION / gripper
        directory.mkdir(parents=True, exist_ok=True)
        for name in manifest.RAW_RECORDS:
            (directory / name).write_text(f'{gripper} {name}\n')
        database = directory / 'experience.sqlite'
        with SqliteExperienceStore(database) as store:
            recorder = ExperienceRecorder(store, SIMULATION)
            assert recorder.record(adaptive_record(gripper, repetition=0)).status == 'inserted'
        freeze.freeze(database, COLLECTION, REVISION, clock=lambda: 1.0e9)
        with (
            database.open('rb') as source,
            gzip.GzipFile(directory / 'experience.sqlite.gz', 'wb', mtime=0) as target,
        ):
            shutil.copyfileobj(source, target)
    _git(root, 'init', '-q')
    _commit(root, 'frozen inputs')
    return root


def _written(repository: Path) -> Path:
    output = repository / 'frozen' / 'experiment_manifest.json'
    manifest.write(manifest.create(repository, clock=lambda: 2.0e9), output)
    return output


def test_the_manifest_hashes_every_frozen_input(repository: Path) -> None:
    data = manifest.create(repository, clock=lambda: 2.0e9)
    roles = {entry['role'] for entry in data['files']}
    assert set(manifest.CONFIGURATION) <= roles
    assert {f'raw:{g}' for g in manifest.GRIPPERS} <= roles
    assert {f'history:{g}' for g in manifest.GRIPPERS} <= roles
    assert set(data['code_trees']) == set(manifest.CODE_TREES)
    assert data['software_revision']['tree_modified'] is False
    for gripper in manifest.GRIPPERS:
        database = repository / data['histories'][gripper]['database']
        assert data['histories'][gripper]['sha256'] == freeze.file_sha256(database)
        assert data['histories'][gripper]['experiences'] == 1


def test_a_fresh_manifest_verifies_and_is_read_only(repository: Path) -> None:
    output = _written(repository)
    assert manifest.problems(output, repository) == []
    assert not output.stat().st_mode & (stat.S_IWUSR | stat.S_IWGRP | stat.S_IWOTH)
    with pytest.raises(SystemExit, match='never replaced'):
        manifest.write(manifest.create(repository), output)


def test_a_modified_tree_is_not_frozen(repository: Path) -> None:
    (repository / manifest.CONFIGURATION['eligibility_policy']).write_text('changed\n')
    with pytest.raises(SystemExit, match='tracked changes'):
        manifest.create(repository)


@pytest.mark.parametrize('role', ['eligibility_policy', 'scenarios', 'task_inputs'])
def test_a_changed_input_fails_verification(repository: Path, role: str) -> None:
    output = _written(repository)
    path = manifest.CONFIGURATION[role]
    (repository / path).write_text('changed\n')
    _commit(repository, 'change')
    found = manifest.problems(output, repository)
    assert f'{path.as_posix()} changed' in found


def test_a_changed_raw_record_fails_verification(repository: Path) -> None:
    output = _written(repository)
    path = manifest.COLLECTION / 'robotiq_2f85' / 'labelling.jsonl'
    (repository / path).write_text('relabelled\n')
    assert f'{path.as_posix()} changed' in manifest.problems(output, repository)


def test_changed_code_fails_verification(repository: Path) -> None:
    output = _written(repository)
    (repository / 'benchmarks' / 'adaptive_grasping' / 'code.py').write_text('# changed\n')
    found = manifest.problems(output, repository)
    assert 'code under benchmarks/adaptive_grasping has uncommitted changes' in found
    _commit(repository, 'change code')
    found = manifest.problems(output, repository)
    assert 'code under benchmarks/adaptive_grasping differs from the frozen revision' in found


def test_an_edited_manifest_fails_verification(repository: Path) -> None:
    output = _written(repository)
    data = json.loads(output.read_text())
    data['histories']['franka_hand']['experiences'] = 99
    output.chmod(0o644)
    output.write_text(json.dumps(data))
    assert 'the manifest itself was edited (content hash differs)' in manifest.problems(
        output, repository
    )


def test_a_writable_or_missing_database_fails_verification(repository: Path) -> None:
    output = _written(repository)
    database = repository / manifest.COLLECTION / 'franka_hand' / 'experience.sqlite'
    database.chmod(0o644)
    assert any('is writable' in p for p in manifest.problems(output, repository))
    database.unlink()
    assert any('is missing (gunzip' in p for p in manifest.problems(output, repository))


def test_the_experiment_check_refuses_another_history_or_policy(
    repository: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    output = _written(repository)
    monkeypatch.setattr(manifest, 'REPOSITORY', repository)
    franka = repository / manifest.COLLECTION / 'franka_hand' / 'experience.sqlite'
    robotiq = repository / manifest.COLLECTION / 'robotiq_2f85' / 'experience.sqlite'
    policy = repository / manifest.CONFIGURATION['eligibility_policy']
    sha = manifest.check(output, franka, 'franka_hand', policy)
    assert sha == json.loads(output.read_text())['content_sha256']
    with pytest.raises(SystemExit, match='not the frozen franka_hand history'):
        manifest.check(output, robotiq, 'franka_hand', policy)
    other = repository / 'other_policy.yaml'
    other.write_text('other\n')
    with pytest.raises(SystemExit, match='not the frozen eligibility policy'):
        manifest.check(output, franka, 'franka_hand', other)


def test_an_approved_experiment_run_needs_the_manifest(tmp_path: Path) -> None:
    approval = tmp_path / 'approval.yaml'
    approval.write_text('schema: experiment-approval/1\nstatus: approved\nconditions: [E1]\n')
    arguments = ['run', '--condition', 'E1', '--gripper', 'franka_hand']
    arguments += ['--history', f'franka_hand={tmp_path / "history.sqlite"}']
    arguments += ['--output', str(tmp_path / 'out'), '--approval', str(approval)]
    with pytest.raises(SystemExit, match='give --manifest'):
        experiment.main(arguments)


def test_a_condition_manifest_serves_only_its_conditions_and_task_inputs(
    repository: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    version_2 = Path('benchmarks/experience_collection/task_inputs_v2.yaml')
    (repository / version_2).write_text('task_inputs_v2.yaml: 2\n')
    _commit(repository, 'version 2 task inputs')
    data = manifest.create(
        repository, clock=lambda: 2.0e9, task_inputs=version_2, conditions=('E2',)
    )
    assert data['conditions'] == ['E2']
    roles = {e['role']: e['path'] for e in data['files']}
    assert roles['task_inputs'] == version_2.as_posix()
    output = repository / 'frozen_E2' / 'experiment_manifest.json'
    manifest.write(data, output)
    monkeypatch.setattr(manifest, 'REPOSITORY', repository)
    franka = repository / manifest.COLLECTION / 'franka_hand' / 'experience.sqlite'
    policy = repository / manifest.CONFIGURATION['eligibility_policy']
    manifest.check(output, franka, 'franka_hand', policy, repository / version_2, 'E2')
    with pytest.raises(SystemExit, match="serves \\['E2'\\], not E1"):
        manifest.check(output, franka, 'franka_hand', policy, repository / version_2, 'E1')
    version_1 = repository / manifest.CONFIGURATION['task_inputs']
    with pytest.raises(SystemExit, match='not the frozen task inputs'):
        manifest.check(output, franka, 'franka_hand', policy, version_1, 'E2')


def test_a_06b_manifest_pins_the_revised_memory_inputs(
    repository: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    for path in manifest.DEVELOPMENT_06B.values():
        (repository / path).write_text(f'{path.name}: 2\n')
    _commit(repository, '06B inputs')
    data = manifest.create(
        repository, clock=lambda: 2.0e9, conditions=('D06B',), development_06b=True
    )
    roles = {e['role'] for e in data['files']}
    assert set(manifest.DEVELOPMENT_06B) <= roles
    output = repository / 'frozen_D06B' / 'experiment_manifest.json'
    manifest.write(data, output)
    monkeypatch.setattr(manifest, 'REPOSITORY', repository)
    franka = repository / manifest.COLLECTION / 'franka_hand' / 'experience.sqlite'
    revised = repository / manifest.DEVELOPMENT_06B['eligibility_policy']
    selection = repository / manifest.DEVELOPMENT_06B['memory_selection_config']
    task_inputs = repository / manifest.CONFIGURATION['task_inputs']
    args = (output, franka, 'franka_hand', revised, task_inputs, 'D06B')
    manifest.check(*args, selection)
    other = repository / 'other_selection.yaml'
    other.write_text('other\n')
    with pytest.raises(SystemExit, match='not a frozen memory selection configuration'):
        manifest.check(*args, other)


def test_d06b_runs_only_the_revised_memory_arm(tmp_path: Path) -> None:
    with pytest.raises(SystemExit, match='give --memory-config and --eligibility-policy'):
        experiment.run('D06B', 'franka_hand', tmp_path / 'h.sqlite', tmp_path / 'out', [], False)


def _hold_collection(repository: Path, collection: Path, repetition: int) -> None:
    """Write a frozen synthetic hold history (with raw records) for each gripper."""
    for gripper in manifest.GRIPPERS:
        directory = repository / collection / gripper
        directory.mkdir(parents=True, exist_ok=True)
        for name in manifest.RAW_RECORDS:
            (directory / name).write_text(f'{collection} {gripper} {name}\n')
        database = directory / 'experience.sqlite'
        with SqliteExperienceStore(database) as store:
            recorder = ExperienceRecorder(store, SIMULATION)
            record = adaptive_record(gripper, repetition=repetition)
            assert recorder.record(record).status == 'inserted'
        freeze.freeze(database, COLLECTION, REVISION, clock=lambda: 1.0e9)
        with (
            database.open('rb') as source,
            gzip.GzipFile(directory / 'experience.sqlite.gz', 'wb', mtime=0) as target,
        ):
            shutil.copyfileobj(source, target)


def test_a_06c_manifest_pins_the_hold_histories_and_both_adaptive_configs(
    repository: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    for path in manifest.DEVELOPMENT_06C.values():
        (repository / path).write_text(f'{path.name}: 3\n')
    for n, collection in enumerate(manifest.HOLD_COLLECTIONS, start=1):
        _hold_collection(repository, collection, n)
    _commit(repository, '06C inputs')
    data = manifest.create(
        repository, clock=lambda: 2.0e9, conditions=('D06C',), development_06c=True
    )
    roles = {e['role'] for e in data['files']}
    assert set(manifest.DEVELOPMENT_06C) <= roles
    assert {'hold_history:franka_hand', 'hold_raw:robotiq_2f85'} <= roles
    assert len(data['hold_histories']['franka_hand']) == 2
    output = repository / 'frozen_D06C' / 'experiment_manifest.json'
    manifest.write(data, output)
    assert manifest.problems(output, repository) == []
    monkeypatch.setattr(manifest, 'REPOSITORY', repository)
    franka = repository / manifest.COLLECTION / 'franka_hand' / 'experience.sqlite'
    holds = [
        repository / c / 'franka_hand' / 'experience.sqlite' for c in manifest.HOLD_COLLECTIONS
    ]
    configs = [
        repository / manifest.DEVELOPMENT_06C[r]
        for r in ('adaptive_config', 'adaptive_config_reduced_hold')
    ]
    args = (
        output,
        franka,
        'franka_hand',
        repository / manifest.DEVELOPMENT_06C['eligibility_policy'],
        repository / manifest.CONFIGURATION['task_inputs'],
        'D06C',
        repository / manifest.DEVELOPMENT_06C['memory_selection_config'],
    )
    manifest.check(*args, holds, configs)
    robotiq_hold = repository / manifest.HOLD_COLLECTIONS[0] / 'robotiq_2f85' / 'experience.sqlite'
    with pytest.raises(SystemExit, match='not a frozen franka_hand hold history'):
        manifest.check(*args, [robotiq_hold], configs)
    other = repository / 'other_adaptive.yaml'
    other.write_text('other\n')
    with pytest.raises(SystemExit, match='not a frozen adaptive configuration'):
        manifest.check(*args, holds, [other])
    holds[0].chmod(0o644)
    assert any('is writable' in p for p in manifest.problems(output, repository))


def test_d06c_and_only_d06c_reads_hold_histories(tmp_path: Path) -> None:
    history, out = tmp_path / 'h.sqlite', tmp_path / 'out'
    selection, policy = tmp_path / 's.yaml', tmp_path / 'p.yaml'
    with pytest.raises(SystemExit, match='give --memory-config and --eligibility-policy'):
        experiment.run('D06C', 'franka_hand', history, out, [], False)
    with pytest.raises(SystemExit, match='only D06C, reads hold histories'):
        experiment.run(
            'D06C',
            'franka_hand',
            history,
            out,
            [],
            False,
            eligibility_policy=policy,
            memory_config=selection,
        )
    with pytest.raises(SystemExit, match='only D06C, reads hold histories'):
        experiment.run(
            'D06B',
            'franka_hand',
            history,
            out,
            [],
            False,
            eligibility_policy=policy,
            memory_config=selection,
            hold_histories=[tmp_path / 'x'],
        )


def test_d06c_declares_five_arms_on_controller_1_1_0() -> None:
    assert experiment.arms('D06C') == (
        'conventional',
        'adaptive',
        'adaptive_reduced_hold',
        'adaptive_matched_fixed',
        'memory_aware',
    )
    assert experiment.arms('D06B') == experiment.POLICY_ORDER
    assert experiment.arm_policy('adaptive_reduced_hold') == 'adaptive'
    default = Path('adaptive_controllers.yaml')
    names = {a: experiment.arm_config('D06C', a, default).name for a in experiment.arms('D06C')}
    assert names == {
        'conventional': 'adaptive_controllers.yaml',  # unused: the conventional arm
        'adaptive': 'adaptive_controllers_interval.yaml',
        'adaptive_reduced_hold': 'adaptive_controllers_reduced_hold.yaml',
        'adaptive_matched_fixed': 'adaptive_controllers_interval.yaml',
        'memory_aware': 'adaptive_controllers_interval.yaml',
    }
    assert experiment.arm_config('D06B', 'adaptive', default) == default


def test_the_reduced_hold_configuration_changes_only_the_hold() -> None:
    from grasping_control.application.adaptive_config import load_adaptive_config
    from test_adaptive_controller import CATALOG, CONFIG

    interval = load_adaptive_config(CATALOG, Path(CONFIG) / 'adaptive_controllers_interval.yaml')
    reduced = load_adaptive_config(
        CATALOG, Path(CONFIG) / 'adaptive_controllers_reduced_hold.yaml'
    )
    assert reduced.version == '1.1.0-reduced-hold' and reduced.status == 'frozen'
    for gripper, hold in (('franka_hand', 20.0), ('robotiq_2f85', 2.5)):
        before = interval.parameters(gripper, 'trajectory')
        after = reduced.parameters(gripper, 'trajectory')
        assert after.hold_effort.value == hold == after.contact_effort.value
        assert replace(after, hold_effort=before.hold_effort) == before

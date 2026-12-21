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

r"""
Immutable experiment manifest for E1 and E2 (05F C14).

``create`` hashes everything the comparative experiment reads or depends
on and writes one read-only JSON manifest: the frozen per-gripper histories
(the database, its freeze manifest and the committed gzip copy), the raw
collection records they were built from, the collection and labelling,
memory selection, eligibility and adaptive configurations, the scenarios,
the task inputs, the labelling code, and the software revision with the
git tree ids of the code the experiment runs. The manifest carries the
SHA-256 of its own canonical content.

``verify`` recomputes every hash and reports each difference; it fails on
any. ``experiment.py run --manifest`` verifies before the first trial and
refuses to run on any difference, so E1 and E2 read exactly the frozen
inputs.

    python benchmarks/memory_aware_experiment/manifest.py create \
        --output results/memory_aware_experiment/frozen/experiment_manifest.json
    python benchmarks/memory_aware_experiment/manifest.py verify \
        --manifest results/memory_aware_experiment/frozen/experiment_manifest.json
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping, Sequence
import gzip
import hashlib
import json
from pathlib import Path
import stat
import subprocess
import sys
import time
from typing import Any

from grasping_control.memory.freeze import file_sha256, FrozenHistoryError, load_manifest, verify

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
SCHEMA = 'experiment-manifest/1'
GRIPPERS = ('franka_hand', 'robotiq_2f85')
COLLECTION = Path('results/experience_collection/sim_supervised_v1')
CONTROL_CONFIG = Path('ros2_ws/src/grasping_control/config')

# role -> repository-relative path
CONFIGURATION: Mapping[str, Path] = {
    'collection_and_labelling_config': CONTROL_CONFIG
    / 'experience_collection_sim_supervised.yaml',
    'memory_selection_config': CONTROL_CONFIG / 'memory_selection.yaml',
    'eligibility_policy': CONTROL_CONFIG / 'memory_eligibility_sim_supervised.yaml',
    'adaptive_config': CONTROL_CONFIG / 'adaptive_controllers.yaml',
    'scenarios': Path('ros2_ws/src/grasping_simulation/config/experimental_scenarios_v2.yaml'),
    'task_inputs': Path('benchmarks/experience_collection/task_inputs_v1.yaml'),
    'labelling_code': Path('benchmarks/experience_collection/labelling.py'),
    'collection_code': Path('benchmarks/experience_collection/collect.py'),
}
# 06B (development experiment D06B): the revised memory-aware arm's inputs,
# added to a manifest created with ``--development-06b``.
DEVELOPMENT_06B: Mapping[str, Path] = {
    'memory_selection_config': CONTROL_CONFIG / 'memory_selection_v2.yaml',
    'eligibility_policy': CONTROL_CONFIG / 'memory_eligibility_evidence_quality.yaml',
    'evidence_quality_index': CONTROL_CONFIG / 'memory_evidence_quality_sim_supervised_v1.json',
}
# 06B step 3 (development evaluation D06C): the inputs of the hold
# decision and of the reduced-hold baseline, added with ``--development-06c``.
DEVELOPMENT_06C: Mapping[str, Path] = {
    'memory_selection_config': CONTROL_CONFIG / 'memory_selection_v3.yaml',
    'eligibility_policy': CONTROL_CONFIG / 'memory_eligibility_hold.yaml',
    'evidence_quality_index': CONTROL_CONFIG / 'memory_evidence_quality_sim_supervised_v2.json',
    'hold_evidence_index': CONTROL_CONFIG / 'memory_hold_evidence_sim_supervised_v1.json',
    'adaptive_config': CONTROL_CONFIG / 'adaptive_controllers_interval.yaml',
    'adaptive_config_reduced_hold': CONTROL_CONFIG / 'adaptive_controllers_reduced_hold.yaml',
}
HOLD_COLLECTIONS = (
    Path('results/experience_collection/sim_supervised_hold_v1'),
    Path('results/experience_collection/sim_supervised_hold_v2'),
)
RAW_RECORDS = (
    'application.jsonl.gz',
    'evaluation_v2.jsonl',
    'load.jsonl',
    'attempts.jsonl',
    'labelling.jsonl',
    'run.json',
    'runs.jsonl',
)
# Code whose git tree must be unchanged for E1 and E2.
CODE_TREES = (
    'ros2_ws/src/grasping_control',
    'ros2_ws/src/grasping_simulation',
    'benchmarks/adaptive_grasping',
    'benchmarks/memory_aware_experiment',
    'benchmarks/experience_collection',
)


def _git(repository: Path, *args: str) -> str:
    return subprocess.run(
        ['git', *args], cwd=repository, capture_output=True, text=True, check=True
    ).stdout.strip()


def _content_sha256(manifest: Mapping[str, Any]) -> str:
    body = {k: v for k, v in manifest.items() if k != 'content_sha256'}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def _gunzip_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with gzip.open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def _entry(repository: Path, role: str, path: Path) -> dict[str, object]:
    full = repository / path
    return {
        'role': role,
        'path': path.as_posix(),
        'sha256': file_sha256(full),
        'size_bytes': full.stat().st_size,
    }


def create(
    repository: Path = REPOSITORY,
    collection: Path = COLLECTION,
    clock: Callable[[], float] = time.time,
    task_inputs: Path = CONFIGURATION['task_inputs'],
    conditions: Sequence[str] = ('E1', 'E2'),
    development_06b: bool = False,
    development_06c: bool = False,
) -> dict[str, Any]:
    """
    Return the manifest of the frozen inputs; refuse a modified tree.

    ``task_inputs`` is the repository-relative task-inputs file the
    conditions read (06A: version 2.0.0 for E2); ``conditions`` are the
    conditions the manifest may serve.
    """
    if _git(repository, 'status', '--porcelain', '--untracked-files=no'):
        raise SystemExit('the working tree has tracked changes: commit them before freezing')
    commit = _git(repository, 'rev-parse', 'HEAD')
    configuration = {**CONFIGURATION, 'task_inputs': task_inputs}
    files = [_entry(repository, role, path) for role, path in configuration.items()]
    if development_06b:
        files += [_entry(repository, role, path) for role, path in DEVELOPMENT_06B.items()]
    if development_06c:
        files += [_entry(repository, role, path) for role, path in DEVELOPMENT_06C.items()]
    histories: dict[str, object] = {}
    holds: dict[str, list[dict[str, object]]] = {}
    for gripper in GRIPPERS:
        directory = collection / gripper
        files += [_entry(repository, f'raw:{gripper}', directory / n) for n in RAW_RECORDS]
        database = directory / 'experience.sqlite'
        frozen = verify(repository / database)
        compressed = directory / 'experience.sqlite.gz'
        if _gunzip_sha256(repository / compressed) != frozen['sha256']:
            raise SystemExit(f'{compressed} does not decompress to the frozen database')
        files += [
            _entry(repository, f'history:{gripper}', compressed),
            _entry(repository, f'history:{gripper}', directory / 'experience.sqlite.frozen.json'),
        ]
        summary = frozen['summary']
        assert isinstance(summary, dict)
        supervision = summary.get('supervision') or {}
        histories[gripper] = {
            'database': database.as_posix(),
            'sha256': frozen['sha256'],
            'compressed': compressed.as_posix(),
            'experiences': summary['experiences'],
            'supervisory_labels': supervision.get('labels'),
            'usable_labels': supervision.get('usable'),
            'label_ids_sha256': supervision.get('label_ids_sha256'),
        }
        for hold_collection in HOLD_COLLECTIONS if development_06c else ():
            directory = hold_collection / gripper
            files += [
                _entry(repository, f'hold_raw:{gripper}', directory / n) for n in RAW_RECORDS
            ]
            database = directory / 'experience.sqlite'
            frozen = verify(repository / database)
            compressed = directory / 'experience.sqlite.gz'
            if _gunzip_sha256(repository / compressed) != frozen['sha256']:
                raise SystemExit(f'{compressed} does not decompress to the frozen database')
            files += [
                _entry(repository, f'hold_history:{gripper}', compressed),
                _entry(
                    repository,
                    f'hold_history:{gripper}',
                    directory / 'experience.sqlite.frozen.json',
                ),
            ]
            holds.setdefault(gripper, []).append(
                {'database': database.as_posix(), 'sha256': frozen['sha256']}
            )
    manifest: dict[str, Any] = {
        'schema': SCHEMA,
        'purpose': (
            f'frozen inputs of the comparative experiment ({", ".join(conditions)}); read-only'
        ),
        'conditions': list(conditions),
        'created_at': clock(),
        'software_revision': {'commit': commit, 'tree_modified': False},
        'code_trees': {p: _git(repository, 'rev-parse', f'{commit}:{p}') for p in CODE_TREES},
        'histories': histories,
        'files': files,
    }
    if development_06c:
        manifest['hold_histories'] = holds
    manifest['content_sha256'] = _content_sha256(manifest)
    return manifest


def write(manifest: Mapping[str, Any], output: Path) -> None:
    """Write the manifest read-only; refuse to replace one."""
    if output.exists():
        raise SystemExit(f'{output} exists: a frozen manifest is never replaced')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    output.chmod(stat.S_IRUSR | stat.S_IRGRP | stat.S_IROTH)


def problems(manifest_path: Path, repository: Path = REPOSITORY) -> list[str]:
    """Return every difference between the manifest and the repository (empty: verified)."""
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    found: list[str] = []
    if manifest.get('schema') != SCHEMA:
        return [f'not an {SCHEMA} manifest']
    if _content_sha256(manifest) != manifest.get('content_sha256'):
        found.append('the manifest itself was edited (content hash differs)')
    for entry in manifest['files']:
        path = repository / entry['path']
        if not path.exists():
            found.append(f'{entry["path"]} is missing')
        elif file_sha256(path) != entry['sha256']:
            found.append(f'{entry["path"]} changed')
    entries = [(g, h) for g, h in manifest['histories'].items()]
    entries += [(g, h) for g, hs in manifest.get('hold_histories', {}).items() for h in hs]
    for gripper, history in entries:
        database = repository / history['database']
        if not database.exists():
            found.append(f'{gripper}: {history["database"]} is missing (gunzip -k the .gz copy)')
            continue
        try:
            frozen = verify(database)
        except FrozenHistoryError as error:
            found.append(f'{gripper}: {error}')
            continue
        if frozen['sha256'] != history['sha256']:
            found.append(f'{gripper}: the freeze manifest names another database')
        if database.stat().st_mode & (stat.S_IWUSR | stat.S_IWGRP | stat.S_IWOTH):
            found.append(f'{gripper}: {history["database"]} is writable')
    commit = manifest['software_revision']['commit']
    try:
        _git(repository, 'merge-base', '--is-ancestor', commit, 'HEAD')
    except subprocess.CalledProcessError:
        found.append(f'the frozen revision {commit} is not an ancestor of HEAD')
    for tree, identifier in manifest['code_trees'].items():
        try:
            current = _git(repository, 'rev-parse', f'HEAD:{tree}')
        except subprocess.CalledProcessError:
            current = 'missing'
        if current != identifier:
            found.append(f'code under {tree} differs from the frozen revision')
        if _git(repository, 'status', '--porcelain', '--untracked-files=no', '--', tree):
            found.append(f'code under {tree} has uncommitted changes')
    return found


def check(
    manifest_path: Path,
    history: Path,
    gripper: str,
    eligibility_policy: Path | None,
    task_inputs: Path | None = None,
    condition: str | None = None,
    memory_config: Path | None = None,
    hold_histories: Sequence[Path] = (),
    adaptive_configs: Sequence[Path] = (),
) -> str:
    """Refuse an experiment run that would read anything but the frozen inputs."""
    found = problems(manifest_path, REPOSITORY)
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    served = manifest.get('conditions')  # absent in a manifest made before 06A: any condition
    if condition is not None and served is not None and condition not in served:
        found.append(f'the manifest serves {served}, not {condition}')
    if task_inputs is not None:
        frozen_inputs = {e['sha256'] for e in manifest['files'] if e['role'] == 'task_inputs'}
        if file_sha256(task_inputs) not in frozen_inputs:
            found.append(f'{task_inputs} is not the frozen task inputs')
    frozen = manifest['histories'].get(gripper)
    if frozen is None:
        found.append(f'the manifest has no history for {gripper}')
    elif load_manifest(history)['sha256'] != frozen['sha256']:
        found.append(f'{history} is not the frozen {gripper} history')
    if eligibility_policy is not None:
        policies = {e['sha256'] for e in manifest['files'] if e['role'] == 'eligibility_policy'}
        if file_sha256(eligibility_policy) not in policies:
            found.append(f'{eligibility_policy} is not the frozen eligibility policy')
    if memory_config is not None:
        configs = {
            e['sha256'] for e in manifest['files'] if e['role'] == 'memory_selection_config'
        }
        if file_sha256(memory_config) not in configs:
            found.append(f'{memory_config} is not a frozen memory selection configuration')
    frozen_holds = {h['sha256'] for h in manifest.get('hold_histories', {}).get(gripper, [])}
    for hold in hold_histories:
        if load_manifest(hold)['sha256'] not in frozen_holds:
            found.append(f'{hold} is not a frozen {gripper} hold history')
    adaptive = {e['sha256'] for e in manifest['files'] if e['role'].startswith('adaptive_config')}
    for config in adaptive_configs:
        if file_sha256(config) not in adaptive:
            found.append(f'{config} is not a frozen adaptive configuration')
    if found:
        raise SystemExit('the frozen experiment inputs do not verify:\n  ' + '\n  '.join(found))
    return str(manifest['content_sha256'])


def main(argv: Sequence[str] | None = None) -> int:
    """Create or verify the experiment manifest."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    commands = parser.add_subparsers(dest='command', required=True)
    creating = commands.add_parser('create')
    creating.add_argument('--output', type=Path, required=True)
    creating.add_argument('--task-inputs', type=Path, default=CONFIGURATION['task_inputs'])
    creating.add_argument('--condition', action='append', default=None)
    creating.add_argument('--development-06b', action='store_true')
    creating.add_argument('--development-06c', action='store_true')
    verifying = commands.add_parser('verify')
    verifying.add_argument('--manifest', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == 'create':
        manifest = create(
            task_inputs=args.task_inputs,
            conditions=tuple(args.condition or ('E1', 'E2')),
            development_06b=args.development_06b,
            development_06c=args.development_06c,
        )
        write(manifest, args.output)
        print(json.dumps({'manifest': str(args.output), 'sha256': manifest['content_sha256']}))
        return 0
    found = problems(args.manifest)
    print(
        json.dumps(
            {'manifest': str(args.manifest), 'verified': not found, 'problems': found}, indent=1
        )
    )
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())

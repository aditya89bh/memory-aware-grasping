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
Tune the conventional baseline on the development objects, or report it on the held-out objects.

``--split development`` runs every speed and effort combination of each
gripper's grid (config.yaml) on the development objects only, summarizes
the combinations and applies the fixed selection rule
(grasping_simulation.conventional_tuning.select). It does not change the
profile file: a selected combination is copied into
ros2_ws/src/grasping_control/config/conventional_profiles.yaml by a
reviewed commit.

``--split held_out`` runs only the frozen profile file's values on the
held-out objects (no grid, so nothing is tuned on them) and reports the
retention, duration and effort. It refuses a profile file whose status is
not ``frozen``.

Native commands are resolved from the profile file with the application's
own adapters and resolver, so the trials use exactly the native values the
conventional controller would send. Retention is measured by the evaluator
(simulator ground truth) and is never an application input.

Needs the ROS 2 workspace built and sourced and the dev virtualenv:

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/conventional_baseline_tuning/tune.py --split development

Results go to results/conventional_baseline_tuning/<gripper>_<split>.json.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import tempfile
from typing import Any

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.grippers import create_adapter
from grasping_control.application.profiles import GraspProfile, load_profiles, ProfileSet
from grasping_control.application.records import Operation
from grasping_control.application.resolution import CapabilityResolver
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_simulation import conventional_tuning as tuning
from grasping_simulation.evaluation import EVALUATION_RULE_VERSION, RetentionCriteria
import mujoco
import yaml

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
CONTROL_CONFIG = REPOSITORY / 'ros2_ws' / 'src' / 'grasping_control' / 'config'
DEFAULT_OUTPUT = REPOSITORY / 'results' / 'conventional_baseline_tuning'
SPLITS = ('development', 'held_out')


def _git(*arguments: str) -> str:
    completed = subprocess.run(
        ['git', *arguments], cwd=REPOSITORY, capture_output=True, text=True, check=False
    )
    return completed.stdout.strip()


def load_config(path: Path) -> dict[str, Any]:
    """Read and check the tuning configuration (a disjoint split)."""
    with path.open(encoding='utf-8') as stream:
        config: dict[str, Any] = yaml.safe_load(stream)
    development = set(config['split']['development'])
    held_out = set(config['split']['held_out'])
    if development & held_out:
        raise ValueError(f'objects in both splits: {sorted(development & held_out)}')
    missing = (development | held_out) - set(config['categories'])
    if missing:
        raise ValueError(f'objects without a declared category: {sorted(missing)}')
    return config


def with_parameters(profile: GraspProfile, speed: float, effort: float) -> GraspProfile:
    """Return ``profile`` with another native speed and effort (same quantities and units)."""
    if profile.speed is None or profile.effort is None:
        raise ValueError(f'{profile.profile_id} has no speed or effort to tune')
    return replace(
        profile,
        speed=replace(profile.speed, value=speed),
        effort=replace(profile.effort, value=effort),
    )


def native_trial(
    resolver: CapabilityResolver,
    profile: GraspProfile,
    object_name: str,
    split: str,
    repetition: int,
    offset: tuple[float, float],
) -> tuning.TuningTrial:
    """Return the trial of ``profile``, resolved as the controller resolves it."""
    opening = resolver.resolve(profile.command(Operation.OPEN, 'tuning-open')).native
    grasp = resolver.resolve(profile.command(Operation.GRASP, 'tuning-grasp')).native
    if grasp.speed is None or grasp.effort is None:
        raise ValueError(f'{profile.profile_id}: the grasp has no native speed or effort')
    return tuning.TuningTrial(
        gripper=profile.gripper,
        object_name=object_name,
        split=split,
        repetition=repetition,
        opened=opening.position,
        target=grasp.position,
        speed=grasp.speed,
        effort=grasp.effort,
        offset_m=offset,
    )


def plan(
    config: dict[str, Any],
    gripper: str,
    split: str,
    profiles: ProfileSet,
    catalog: CapabilityCatalog,
) -> list[tuple[tuning.TuningTrial, str]]:
    """Return the trials of ``gripper`` on ``split`` with each trial's profile id."""
    backend = config['backend']
    grid = config['grippers'][gripper]
    repetitions = config['repetitions']
    offsets = tuning.placement_offsets(
        int(repetitions['seed']), int(repetitions['count']), float(repetitions['max_offset_m'])
    )
    resolver = CapabilityResolver(create_adapter(catalog, gripper, backend, CONTROL_CONFIG))
    planned = []
    for object_name in config['split'][split]:
        profile = profiles.profiles[(gripper, backend, config['categories'][object_name])]
        if split == 'development':
            variants = [
                with_parameters(profile, float(speed), float(effort))
                for speed in grid['speeds']
                for effort in grid['efforts']
            ]
        else:
            variants = [profile]  # the frozen profile only
        for variant in variants:
            for repetition, offset in enumerate(offsets):
                trial = native_trial(resolver, variant, object_name, split, repetition, offset)
                planned.append((trial, variant.profile_id))
    return planned


def main(argv: list[str] | None = None) -> None:
    """Run the requested split for each gripper and write one result file each."""
    parser = argparse.ArgumentParser(description='Tune or report the conventional baseline.')
    parser.add_argument('--config', type=Path, default=HERE / 'config.yaml')
    parser.add_argument('--split', choices=SPLITS, required=True)
    parser.add_argument('--gripper', action='append', help='only this gripper (repeatable)')
    parser.add_argument(
        '--profiles', type=Path, default=CONTROL_CONFIG / 'conventional_profiles.yaml'
    )
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        '--require-clean', action='store_true', help='fail if the working tree has changes'
    )
    arguments = parser.parse_args(argv)
    if arguments.require_clean and _git('status', '--porcelain'):
        parser.error('the working tree has uncommitted changes')
    config = load_config(arguments.config)
    catalog = load_capabilities(
        CONTROL_CONFIG / 'capabilities.yaml', load_limits(CONTROL_CONFIG / 'grippers.yaml')
    )
    profiles = load_profiles(catalog, arguments.profiles, CONTROL_CONFIG)
    if arguments.split == 'held_out' and profiles.status != 'frozen':
        parser.error(f'held-out trials need a frozen profile file, not {profiles.status!r}')
    criteria = RetentionCriteria(**{k: float(v) for k, v in config['retention'].items()})
    share = Path(get_package_share_directory('grasping_simulation'))
    selected = arguments.gripper or sorted(config['grippers'])
    arguments.output.mkdir(parents=True, exist_ok=True)
    provenance = {
        'config': str(arguments.config.resolve().relative_to(REPOSITORY)),
        'config_sha256': hashlib.sha256(arguments.config.read_bytes()).hexdigest(),
        'profiles': {
            'source': str(arguments.profiles.resolve().relative_to(REPOSITORY)),
            'sha256': profiles.sha256,
            'version': profiles.version,
            'status': profiles.status,
        },
        'code_revision': _git('rev-parse', 'HEAD'),
        'uncommitted_changes': bool(_git('status', '--porcelain')),
        'environment': {
            'python': platform.python_version(),
            'mujoco': mujoco.__version__,
            'platform': platform.platform(),
        },
        'retention': {**asdict(criteria), 'rule_version': EVALUATION_RULE_VERSION},
        'model': 'headless replica of the trajectory backend (grasping_simulation.force_control)',
        'evaluator_data': 'simulator ground truth; offline tuning only, never a controller input',
    }
    with tempfile.TemporaryDirectory() as scratch:
        for gripper in selected:
            grid = config['grippers'][gripper]
            settings = tuning.TrialSettings(
                observation_window_s=_window(profiles, gripper, config['backend']),
                settle_tolerance=float(grid['settle_tolerance']),
                open_speed=float(grid['open_speed']),
            )
            records = []
            for trial, profile_id in plan(config, gripper, arguments.split, profiles, catalog):
                measurement = tuning.run_trial(
                    trial, settings, criteria, Path(scratch), share / 'mjcf', share / 'config'
                )
                records.append({**tuning.trial_record(trial, measurement), 'profile': profile_id})
            summaries = tuning.summarize(records)
            content: dict[str, Any] = {
                'gripper': gripper,
                'split': arguments.split,
                'objects': config['split'][arguments.split],
                **provenance,
                'settings': asdict(settings),
                'preliminary': True,
                'summaries': [asdict(s) for s in summaries],
                'trials': records,
            }
            if arguments.split == 'development':
                chosen = tuning.select(summaries)
                content['seed'] = grid['seed']
                content['selection'] = {
                    'rule': 'highest retention rate; one-step effort margin; lowest effort; '
                    'shortest mean closing duration; lowest speed',
                    'speed': chosen.speed,
                    'effort': chosen.effort,
                }
            path = arguments.output / f'{gripper}_{arguments.split}.json'
            path.write_text(json.dumps(content, indent=1) + '\n', encoding='utf-8')
            print(f'{gripper} {arguments.split}: {len(records)} trials -> {path}')
            for summary in summaries:
                print(
                    f'  speed {summary.speed:g} effort {summary.effort:g}: '
                    f'{summary.retained}/{summary.trials} retained, '
                    f'closing {summary.mean_closing_duration_s:.2f} s'
                )
            if 'selection' in content:
                print(f'  selected: speed {chosen.speed:g}, effort {chosen.effort:g}')


def _window(profiles: ProfileSet, gripper: str, backend: str) -> float:
    windows = {
        p.observation_window_s
        for (g, b, _), p in profiles.profiles.items()
        if (g, b) == (gripper, backend)
    }
    if len(windows) != 1:
        raise ValueError(f'{gripper}: expected one observation window, got {sorted(windows)}')
    return windows.pop()


if __name__ == '__main__':
    main()

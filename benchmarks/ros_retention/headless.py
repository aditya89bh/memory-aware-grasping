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
Run the experimental scenarios headless, for comparison with ROS 2.

The same scenarios as measure.py (experimental_scenarios_v1.yaml,
development and validation only), each run once headless with the frozen
conventional profile's native values (resolved by the application's own
adapter and resolver, as the conventional baseline tuning does) through
grasping_simulation.conventional_tuning.run_trial: force_pid model, static
pedestal whose collisions are removed for the retention test, load applied
with ``xfrc_applied`` in the world frame. Headless runs are deterministic.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/ros_retention/headless.py --split validation

Results: results/ros_retention/<splits>/headless.jsonl (one evaluator
record per scenario, keyed by the same trial ids as measure.py).
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import asdict
import json
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from grasping_control.application.grippers import create_adapter
from grasping_control.application.profiles import load_profiles
from grasping_control.application.records import Operation
from grasping_control.application.resolution import CapabilityResolver
from grasping_control.application.selection import select_profile, TaskContext
from grasping_control.capabilities import load_capabilities
from grasping_simulation import conventional_tuning as tuning
from grasping_simulation import scenes
from grasping_simulation.evaluation import EvaluationRecord, RetentionCriteria
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, ScenarioSet
import numpy as np

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
CONTROL_CONFIG = REPOSITORY / 'ros2_ws' / 'src' / 'grasping_control' / 'config'
DEFAULT_OUTPUT = REPOSITORY / 'results' / 'ros_retention'
SPLITS = ('development', 'validation')
BACKEND = 'trajectory'
CATEGORY_WIDTHS = (('small', 0.040), ('medium', 0.060), ('large', 0.075))
# The conventional baseline tuning's trial constants (benchmarks/
# conventional_baseline_tuning/config.yaml), native units.
SETTINGS = {
    'franka_hand': tuning.TrialSettings(1.0, 0.0005, 0.1),
    'robotiq_2f85': tuning.TrialSettings(1.0, 0.005, 1.5),
}


def declared_category(width_m: float) -> str:
    """Return the category a task declares for an object of ``width_m`` (as measure.py)."""
    for category, limit in CATEGORY_WIDTHS:
        if width_m <= limit + 1e-9:
            return category
    return ''


def trial_id(scenario: Scenario) -> str:
    """Return the trial id of ``scenario`` (as measure.py)."""
    return scenario.scenario_id.replace('/', '-')


def headless_trial(scenario: Scenario) -> tuple[tuning.TuningTrial, str]:
    """Return the frozen profile's trial for ``scenario`` and the profile id."""
    catalog = load_capabilities()
    profiles = load_profiles(catalog)
    if profiles.status != 'frozen':
        raise SystemExit(f'the profile file is {profiles.status!r}, not frozen')
    width = scenes.find_object(scenario.object_name).width
    context = TaskContext('headless', object_category=declared_category(width) or None)
    profile = select_profile(profiles, scenario.gripper, BACKEND, context).profile
    resolver = CapabilityResolver(
        create_adapter(catalog, scenario.gripper, BACKEND, CONTROL_CONFIG)
    )
    opening = resolver.resolve(profile.command(Operation.OPEN, 'headless-open')).native
    grasp = resolver.resolve(profile.command(Operation.GRASP, 'headless-grasp')).native
    assert grasp.speed is not None and grasp.effort is not None
    trial = tuning.TuningTrial(
        gripper=scenario.gripper,
        object_name=scenario.object_name,
        split='development' if scenario.split == 'development' else 'held_out',
        repetition=scenario.repetition,
        opened=opening.position,
        target=grasp.position,
        speed=grasp.speed,
        effort=grasp.effort,
        offset_m=scenario.offset_m,
    )
    return trial, profile.profile_id


def run_scenario(scenarios: ScenarioSet, scenario: Scenario) -> EvaluationRecord:
    """Run ``scenario`` headless; return its evaluator record."""
    trial, profile_id = headless_trial(scenario)
    criteria = RetentionCriteria(
        max_displacement_m=float(scenarios.retention['max_displacement_m']),
        window_s=float(scenarios.retention['window_s']),
        load_n=float(np.linalg.norm(scenario.load.force_n)),
    )
    share = Path(get_package_share_directory('grasping_simulation'))
    with tempfile.TemporaryDirectory() as scratch:
        measured = tuning.run_trial(
            trial,
            SETTINGS[scenario.gripper],
            criteria,
            Path(scratch),
            share / 'mjcf',
            share / 'config',
            force_n=scenario.load.force_n,
        )
    measurements: dict[str, float | None] = {
        key: (float(value) if isinstance(value, (int, float, bool)) else None)
        for key, value in asdict(measured).items()
        if key != 'label'
    }
    measurements.update(
        load_fx_n=scenario.load.force_n[0],
        load_fy_n=scenario.load.force_n[1],
        load_fz_n=scenario.load.force_n[2],
    )
    return EvaluationRecord(
        trial_id=trial_id(scenario),
        gripper=scenario.gripper,
        backend=BACKEND,
        object_name=scenario.object_name,
        label=measured.label,
        criteria=criteria,
        measurements=measurements,
        source=f'evaluator:headless:{profile_id}',
    )


def main(argv: Sequence[str] | None = None) -> int:
    """Parse the arguments and run."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    parser.add_argument('--split', action='append', choices=SPLITS, required=True)
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--object', action='append', default=[])
    parser.add_argument('--load', action='append', default=[])
    parser.add_argument('--repetitions', type=int, default=None)
    parser.add_argument('--output', type=Path, default=None)
    arguments = parser.parse_args(argv)
    scenarios = load_scenarios()
    output = arguments.output or DEFAULT_OUTPUT / '_'.join(arguments.split)
    output.mkdir(parents=True, exist_ok=True)
    count = 0
    with (output / 'headless.jsonl').open('w', encoding='utf-8') as stream:
        for split in arguments.split:
            for scenario in scenarios.scenarios(split):
                if arguments.gripper and scenario.gripper not in arguments.gripper:
                    continue
                if arguments.object and scenario.object_name not in arguments.object:
                    continue
                if arguments.load and scenario.load.name not in arguments.load:
                    continue
                if (
                    arguments.repetitions is not None
                    and scenario.repetition >= arguments.repetitions
                ):
                    continue
                record = run_scenario(scenarios, scenario)
                stream.write(record.to_json() + '\n')
                count += 1
                print(
                    f'{record.trial_id}: {record.label.value} '
                    f'({record.measurements["displacement_under_load_m"]:.5f} m)'
                )
    print(json.dumps({'scenarios': count, 'output': str(output / 'headless.jsonl')}))
    return 0


if __name__ == '__main__':
    sys.exit(main())

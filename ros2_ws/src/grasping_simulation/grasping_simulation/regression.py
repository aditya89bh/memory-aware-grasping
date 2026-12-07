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
Regression metrics of the simulated grippers.

Computes a fixed set of physics results for both grippers with the MuJoCo
Python bindings: free closing and opening trajectories of the actuated
joint and, for every shared grasp test object, where the gripper stops, the
contact forces and where the object ends up. test/test_regression.py
compares them with the recorded baseline (test/data/regression_baseline.json)
so that a change of MuJoCo, a model or a scene is detected.

Two versioned baselines exist and are kept apart:

- **v1** (``--actuation servo``, test/data/regression_baseline.json): the
  position-servo models of P01, commanded by ``ctrl``. Unchanged since P01;
  test/test_regression.py.
- **v2** (``--actuation force_pid``,
  test/data/regression_baseline_v2_force_pid.json): the force-actuated models
  with the headless replica of the position PID
  (grasping_simulation.force_control), at several speeds and effort limits;
  test/test_regression_force_pid.py.

Regenerate a baseline after an intended change and review the diff:

    python3 -m grasping_simulation.regression --mjcf <package>/mjcf
        --output <package>/test/data/regression_baseline.json

    python3 -m grasping_simulation.regression --actuation force_pid
        --mjcf <package>/mjcf --config <package>/config
        --output <package>/test/data/regression_baseline_v2_force_pid.json

(one command line each; see docs/simulation/integration.md).
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import tempfile
from typing import Any

from grasping_simulation import parameter_response, scenes
from grasping_simulation.contacts import object_contact_forces

SAMPLE_TIMES = (0.05, 0.1, 0.2, 0.3, 0.5, 1.0)  # s after the command changes
GRASP_DURATION = {'franka_hand': 1.5, 'robotiq_2f85': 3.0}  # s, until at rest
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
OPEN = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}


def _free_motion(gripper: str, mjcf_dir: Path, directory: Path) -> dict[str, list[float]]:
    """Actuated-joint positions while closing, then opening, in the gripper-only scene."""
    sim = scenes.headless_scene(gripper, None, directory, mjcf_dir)
    actuator = scenes.GRIPPERS[gripper].actuator
    result: dict[str, list[float]] = {}
    with sim:
        for phase, target in (('closing', CLOSED[gripper]), ('opening', OPEN[gripper])):
            sim.data.actuator(actuator).ctrl[0] = target
            start = sim.time
            samples = []
            for sample_time in SAMPLE_TIMES:
                sim.step_for(start + sample_time - sim.time)
                samples.append(float(sim.data.joint(actuator).qpos[0]))
            result[phase] = samples
    return result


def _grasp(gripper: str, object_name: str, mjcf_dir: Path, directory: Path) -> dict[str, Any]:
    """Close fully on ``object_name``; return where everything comes to rest."""
    config = scenes.GRIPPERS[gripper]
    with scenes.headless_scene(gripper, object_name, directory, mjcf_dir) as sim:
        sim.data.actuator(config.actuator).ctrl[0] = CLOSED[gripper]
        sim.step_for(GRASP_DURATION[gripper])
        forces = object_contact_forces(sim.model, sim.data, 'object', config.root_body)
        return {
            'joint_position': float(sim.data.joint(config.actuator).qpos[0]),
            'object_position': [float(v) for v in sim.data.body('object').xpos],
            'contact_normal_force': {body: forces[body] for body in sorted(forces)},
        }


def compute_metrics(mjcf_dir: Path | None = None) -> dict[str, Any]:
    """Compute all regression metrics."""
    import mujoco

    mjcf = mjcf_dir or scenes.mjcf_directory()
    metrics: dict[str, Any] = {
        'mujoco_version': mujoco.__version__,
        'sample_times': list(SAMPLE_TIMES),
        'grippers': {},
    }
    with tempfile.TemporaryDirectory() as directory:
        for gripper in sorted(scenes.GRIPPERS):
            metrics['grippers'][gripper] = {
                'free_motion': _free_motion(gripper, mjcf, Path(directory)),
                'grasps': {
                    name: _grasp(gripper, name, mjcf, Path(directory))
                    for name in sorted(scenes.OBJECTS)
                },
            }
    return metrics


# v2: force-actuated models. Fixed cases in native units (Franka: m, m/s, N;
# Robotiq: rad, rad/s, N*m), within grasping_control's config/grippers.yaml.
FORCE_BASELINE_VERSION = 2
FORCE_GRIDS = {
    'franka_hand': parameter_response.GripperGrid(
        opened=0.04,
        targets=(0.0,),
        speeds=(0.01, 0.05, 0.1),  # minimum-ish, default, maximum
        efforts=(5.0, 20.0, 60.0),  # low, default, high
        objects=(None,),
        tolerance=0.002,
        hold=1.0,
    ),
    'robotiq_2f85': parameter_response.GripperGrid(
        opened=0.0,
        targets=(0.8,),
        speeds=(0.2, 1.0, 1.5),
        efforts=(0.5, 2.5, 5.0),
        objects=(None,),
        tolerance=0.01,
        hold=1.0,
    ),
}
DEFAULT_SPEED = {'franka_hand': 0.05, 'robotiq_2f85': 1.0}
DEFAULT_EFFORT = {'franka_hand': 20.0, 'robotiq_2f85': 5.0}
EFFORT_OBJECT = 'cylinder_d50'


def force_cases(gripper: str) -> dict[str, parameter_response.Trial]:
    """Return the named v2 cases of ``gripper``: fully closing in each case."""
    grid = FORCE_GRIDS[gripper]
    (target,) = grid.targets
    speed, effort = DEFAULT_SPEED[gripper], DEFAULT_EFFORT[gripper]
    cases = {}
    for value in grid.speeds:  # free motion at each speed
        cases[f'free/speed={value:g}'] = parameter_response.Trial(
            gripper, None, target, value, effort
        )
    for name in sorted(scenes.OBJECTS):  # every object, defaults
        cases[f'grasp/{name}'] = parameter_response.Trial(gripper, name, target, speed, effort)
    for value in grid.efforts:  # one object, each effort
        cases[f'grasp/{EFFORT_OBJECT}/effort={value:g}'] = parameter_response.Trial(
            gripper, EFFORT_OBJECT, target, speed, value
        )
    return cases


def compute_force_metrics(
    mjcf_dir: Path | None = None, config_dir: Path | None = None
) -> dict[str, Any]:
    """Compute the v2 (force_pid) regression metrics."""
    import mujoco

    mjcf = mjcf_dir or scenes.mjcf_directory()
    config = config_dir or mjcf.parent / 'config'
    metrics: dict[str, Any] = {
        'baseline_version': FORCE_BASELINE_VERSION,
        'actuation': 'force_pid',
        'mujoco_version': mujoco.__version__,
        'grippers': {},
    }
    with tempfile.TemporaryDirectory() as directory:
        for gripper in sorted(scenes.GRIPPERS):
            grid = FORCE_GRIDS[gripper]
            metrics['grippers'][gripper] = {
                name: {
                    **asdict(trial),
                    **asdict(
                        parameter_response.run_trial(trial, grid, Path(directory), mjcf, config)
                    ),
                }
                for name, trial in force_cases(gripper).items()
            }
    return metrics


def main(argv: list[str] | None = None) -> None:
    """Write the metrics as JSON."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0] if __doc__ else None)
    parser.add_argument('--actuation', choices=['servo', 'force_pid'], default='servo')
    parser.add_argument('--mjcf', type=Path, default=None, help='package mjcf directory')
    parser.add_argument('--config', type=Path, default=None, help='package config directory')
    parser.add_argument('--output', type=Path, required=True, help='JSON file to write')
    arguments = parser.parse_args(argv)
    if arguments.actuation == 'servo':
        metrics = compute_metrics(arguments.mjcf)
    else:
        metrics = compute_force_metrics(arguments.mjcf, arguments.config)
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(metrics, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()

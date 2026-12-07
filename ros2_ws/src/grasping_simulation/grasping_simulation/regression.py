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

Regenerate the baseline after an intended change and review the diff:

    python3 -m grasping_simulation.regression --mjcf <package>/mjcf
        --output <package>/test/data/regression_baseline.json

(one command line; see docs/simulation/integration.md).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import tempfile
from typing import Any

from grasping_simulation import scenes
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


def main(argv: list[str] | None = None) -> None:
    """Write the metrics as JSON."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0] if __doc__ else None)
    parser.add_argument('--mjcf', type=Path, default=None, help='package mjcf directory')
    parser.add_argument('--output', type=Path, required=True, help='JSON file to write')
    arguments = parser.parse_args(argv)
    metrics = compute_metrics(arguments.mjcf)
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(metrics, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()

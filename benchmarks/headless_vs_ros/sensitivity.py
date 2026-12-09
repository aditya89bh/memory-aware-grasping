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
Controlled headless experiments on the Robotiq headless/ROS 2 disagreements.

03C found 14 Robotiq small-cylinder scenarios whose headless and ROS 2
retention labels disagree; in 12 the object fell headless and was held
through ROS 2. This experiment re-runs, headless, the scenarios of those
14 whose objects are in the development split (never validation or
reserved objects), each with the frozen profile, while varying one
condition at a time:

- ``hold_s``: extra time with the closing target commanded before the
  support is removed and the load applied (the ROS 2 trial holds longer:
  the controller's trial ends, then the evaluator removes the support);
- ``reset_integral``: the PI integral set to zero at the start of the load
  (does the accumulated integral carry the grip?);
- ``support``: the static pedestal whose collisions are disabled at the load
  (headless, as in 03C), or the removable ``free`` (ROS 2 scenario v1) or
  ``anchored`` (scenario v2) support moved away as the ROS 2 evaluator does.

For each run it records the actuator output and PI integral just before the
load, the finger position, the object's displacement during the grasp and
under the load, and the first time (from the start of the closing) the
object lost all contact while the target was still commanded before the
load. Writes sensitivity.json.

    python benchmarks/headless_vs_ros/sensitivity.py --output results/headless_vs_ros
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
import json
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from grasping_simulation import conventional_tuning as tuning
from grasping_simulation import scenes
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario
from grasping_simulation.force_control import load_gains, RampController
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ros_retention'))
import headless  # noqa: E402  (benchmarks/ros_retention/headless.py)

# 03C disagreements (results/ros_retention/development_validation/comparison.json)
# whose objects are in the development split.
DISAGREEMENTS = (
    'v1-robotiq_2f85-cyl_s025_h060_m0050_f100-r1-down_2n5',
    'v1-robotiq_2f85-cyl_s025_h060_m0050_f100-r1-down_5n',
    'v1-robotiq_2f85-cyl_s025_h060_m0050_f100-r2-down_10n',
    'v1-robotiq_2f85-cyl_s025_h060_m0050_f100-r2-down_2n5',
    'v1-robotiq_2f85-cyl_s025_h060_m0050_f100-r2-down_5n',
    'v1-robotiq_2f85-cyl_s040_h060_m0050_f100-r2-down_10n',
    'v1-robotiq_2f85-cyl_s040_h060_m0050_f100-r2-down_5n',
)
HOLDS_S = tuple(round(0.25 * step, 2) for step in range(13))  # 0 to 3 s


@dataclass(frozen=True)
class Run:
    """One headless run of a scenario under one condition."""

    hold_s: float
    reset_integral: bool
    support: str
    finger_position: float  # native, just before the load
    actuator_output: float  # native effort, just before the load
    integral: float  # PI integral, just before the load
    displacement_during_grasp_m: float
    displacement_under_load_m: float
    lost_contact_s: float | None  # first time with no object contact before the load


SUPPORTS = ('static', 'free', 'anchored')


def run(
    scenario: Scenario, hold_s: float, reset_integral: bool, share: Path, support: str = 'static'
) -> Run:
    """Run ``scenario`` headless as headless.py does, with one condition changed."""
    trial, _ = headless.headless_trial(scenario)
    settings = headless.SETTINGS[scenario.gripper]
    joint = scenes.GRIPPERS[trial.gripper].actuator
    gains = load_gains(share / 'config' / trial.gripper / 'pids.yaml', joint)
    with tempfile.TemporaryDirectory() as scratch:
        removable = support != 'static'
        with scenes.headless_scene(
            trial.gripper,
            trial.object_name,
            Path(scratch),
            share / 'mjcf',
            'force_pid',
            removable_support=removable,
            support=support if removable else 'free',
        ) as sim:
            placement = sim.data.joint('object_joint').qpos
            placement[0] += trial.offset_m[0]
            placement[1] += trial.offset_m[1]
            mujoco.mj_forward(sim.model, sim.data)
            controller = RampController(sim, joint, gains)
            controller.effort = trial.effort
            travel = abs(trial.opened - controller.position())
            controller.move(trial.opened, settings.open_speed, travel / settings.open_speed)
            duration = (
                abs(trial.target - trial.opened) / trial.speed
                + settings.observation_window_s
                + hold_s
            )
            start = sim.data.body('object').xpos.copy()
            begin = sim.time
            object_body = sim.model.body('object').id
            lost: float | None = None
            for time, _, _ in controller.ramp(trial.target, trial.speed, duration):
                touching = any(
                    object_body
                    in (
                        sim.model.geom_bodyid[sim.data.contact[i].geom1],
                        sim.model.geom_bodyid[sim.data.contact[i].geom2],
                    )
                    for i in range(sim.data.ncon)
                )
                if lost is None and not touching:
                    lost = time - begin
            output = float(sim.data.actuator(joint).ctrl[0])
            integral = controller._integral
            position = controller.position()
            before = sim.data.body('object').xpos.copy()
            if reset_integral:
                controller._integral = 0.0
            if removable:  # moved away, as the ROS 2 evaluator does
                state = sim.data.joint(scenes.SUPPORT_JOINT)
                state.qpos[0] = 0.3
                state.qvel[:] = 0.0
                mujoco.mj_forward(sim.model, sim.data)
            else:  # collisions disabled, as the headless evaluation does
                pedestal = sim.model.geom(tuning.SUPPORT_GEOM).id
                sim.model.geom_contype[pedestal] = 0
                sim.model.geom_conaffinity[pedestal] = 0
            sim.data.xfrc_applied[sim.model.body('object').id, :3] = scenario.load.force_n
            for _ in controller.ramp(trial.target, trial.speed, 1.0):
                pass
            moved = float(np.linalg.norm(sim.data.body('object').xpos - before))
    return Run(
        hold_s,
        reset_integral,
        support,
        position,
        output,
        integral,
        float(np.linalg.norm(before - start)),
        moved,
        lost,
    )


def main(argv: Sequence[str] | None = None) -> int:
    """Run every development disagreement under each condition; write sensitivity.json."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    share = Path(get_package_share_directory('grasping_simulation'))
    scenarios = load_scenarios()
    chosen = [
        s for s in scenarios.scenarios('development') if headless.trial_id(s) in DISAGREEMENTS
    ]
    assert len(chosen) == len(DISAGREEMENTS)
    report: dict[str, object] = {}
    for scenario in chosen:
        runs = [
            run(scenario, hold, False, share, support) for support in SUPPORTS for hold in HOLDS_S
        ]
        reset = run(scenario, 0.0, True, share)
        report[headless.trial_id(scenario)] = [run_.__dict__ for run_ in [*runs, reset]]
        held = {
            support: sum(
                r.support == support and r.displacement_under_load_m <= 0.005 for r in runs
            )
            for support in SUPPORTS
        }
        print(
            f'{headless.trial_id(scenario)}: retained at '
            + ', '.join(f'{held[s]}/{len(HOLDS_S)} ({s})' for s in SUPPORTS)
            + f' hold times; output {runs[0].actuator_output:.3f}, integral '
            f'{runs[0].integral:.4f}; integral reset: '
            f'{reset.displacement_under_load_m * 1000:.1f} mm '
            f'(baseline {runs[0].displacement_under_load_m * 1000:.1f} mm)'
        )
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'sensitivity.json').write_text(
        json.dumps({'holds_s': HOLDS_S, 'scenarios': report}, indent=1) + '\n', encoding='utf-8'
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())

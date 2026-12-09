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
Check that scenario objects rest where they are placed, before any grasp.

For every object of the development and validation splits (never the
reserved evaluation split), each gripper and each scenario placement
(ExperimentalScenarios.offsets), loads the headless evaluation scene with
the gripper open and idle (force_pid, zero force), places the object at the
offset, steps ``--duration`` seconds of simulated time and records the
object's displacement and tilt from its placed pose, on three supports:

- ``static``: the static pedestal of the headless evaluation;
- ``free``: the removable free support of the ROS 2 evaluation (scenario v1);
- ``anchored``: the removable anchored support (scenario v2).

A placement is stable if the object moves at most ``--max-motion`` and
tilts at most ``--max-tilt`` within the duration (criterion v2's rest
limits; the default 2 s covers the 0.5 s settle and the time to first
contact, at most 0.3 s headless, with a margin). Writes stability.json and
prints the unstable placements.

    python benchmarks/scenario_stability/stability.py --output results/scenario_stability
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
import math
from pathlib import Path
import sys
import tempfile

from grasping_simulation import scenes
from grasping_simulation.evaluation import RetentionCriteriaV2
from grasping_simulation.experimental_scenarios import load_scenarios, ScenarioSet
import mujoco
import numpy as np
from numpy.typing import NDArray

SUPPORTS = ('static', 'free', 'anchored')
SPLITS = ('development', 'validation')  # never the reserved evaluation split
SAMPLES_S = (0.5, 1.0, 2.0)


def tilt_deg(wxyz: NDArray[np.float64]) -> float:
    """Return the angle (degrees) between a body's z axis and the world's."""
    _, x, y, _ = wxyz
    return math.degrees(math.acos(float(np.clip(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0))))


def measure(
    gripper: str,
    object_name: str,
    offset: tuple[float, float],
    support: str,
    duration: float,
    directory: Path,
) -> dict[str, object]:
    """Return the object's motion from its placed pose on ``support``."""
    removable = support != 'static'
    sim = scenes.headless_scene(
        gripper,
        object_name,
        directory,
        actuation='force_pid',
        removable_support=removable,
        support=support if removable else 'free',
    )
    try:
        sim.data.joint('object_joint').qpos[:2] += offset
        mujoco.mj_forward(sim.model, sim.data)
        start = sim.data.body('object').xpos.copy()
        samples = {}
        motion = tilt = 0.0
        for stamp in sorted({*SAMPLES_S, duration}):
            if stamp > duration:
                continue
            while sim.data.time < stamp:
                mujoco.mj_step(sim.model, sim.data)
                motion = max(motion, float(np.linalg.norm(sim.data.body('object').xpos - start)))
                tilt = max(tilt, tilt_deg(sim.data.body('object').xquat))
            samples[f'{stamp:g}'] = {'motion_m': motion, 'tilt_deg': tilt}
        return {'max_motion_m': motion, 'max_tilt_deg': tilt, 'samples': samples}
    finally:
        sim.close()


def run(
    scenarios: ScenarioSet, duration: float, max_motion: float, max_tilt: float
) -> list[dict[str, object]]:
    """Measure every placement of the development and validation splits."""
    rows = []
    with tempfile.TemporaryDirectory() as directory:
        for split in SPLITS:
            for object_name in scenarios.splits[split]:
                for gripper in scenarios.grippers:
                    offsets = scenarios.offsets(gripper, object_name)
                    for repetition, offset in enumerate(offsets):
                        for support in SUPPORTS:
                            result = measure(
                                gripper,
                                object_name,
                                offset,
                                support,
                                duration,
                                Path(directory) / support,
                            )
                            motion = result['max_motion_m']
                            tilt = result['max_tilt_deg']
                            assert isinstance(motion, float) and isinstance(tilt, float)
                            rows.append(
                                {
                                    'split': split,
                                    'gripper': gripper,
                                    'object_name': object_name,
                                    'repetition': repetition,
                                    'offset_m': list(offset),
                                    'support': support,
                                    'stable': motion <= max_motion and tilt <= max_tilt,
                                    **result,
                                }
                            )
    return rows


def main(argv: Sequence[str] | None = None) -> int:
    """Measure, write stability.json and print the unstable placements."""
    criteria = RetentionCriteriaV2()
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=2.0)
    parser.add_argument('--max-motion', type=float, default=criteria.max_rest_motion_m)
    parser.add_argument('--max-tilt', type=float, default=criteria.max_placement_tilt_deg)
    args = parser.parse_args(argv)
    scenarios = load_scenarios()
    rows = run(scenarios, args.duration, args.max_motion, args.max_tilt)
    args.output.mkdir(parents=True, exist_ok=True)
    report = {
        'scenario_set': scenarios.version,
        'duration_s': args.duration,
        'max_motion_m': args.max_motion,
        'max_tilt_deg': args.max_tilt,
        'placements': rows,
    }
    (args.output / 'stability.json').write_text(
        json.dumps(report, indent=1, sort_keys=True) + '\n', encoding='utf-8'
    )
    for support in SUPPORTS:
        mine = [row for row in rows if row['support'] == support]
        unstable = [row for row in mine if not row['stable']]
        print(f'{support}: {len(mine) - len(unstable)}/{len(mine)} stable')
        for row in unstable:
            motion, tilt = row['max_motion_m'], row['max_tilt_deg']
            assert isinstance(motion, float) and isinstance(tilt, float)
            print(
                f'  {row["gripper"]} {row["object_name"]} r{row["repetition"]}: '
                f'{motion * 1000:.2f} mm, {tilt:.2f} deg'
            )
    return 0


if __name__ == '__main__':
    sys.exit(main())

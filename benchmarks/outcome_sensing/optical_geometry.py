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
Optical sensing geometry study (05B C02): where a fixed beam could see the object.

Kinematic only (no dynamics): for each gripper and each development object
of scenario set v2 (excluded objects skipped, the reserved split never
read), the composed evaluation scene gets candidate MuJoCo ``rangefinder``
sites fixed to the world (a ray from the site along its z axis to the
nearest geom of another body; -1 without a hit). For each candidate the
study records:

- the reading with the object at rest at its placement;
- whether the fingers cross the beam anywhere in their range of motion
  (the object removed, the finger joints swept from open to closed);
- the change of the reading when the object is displaced along x, y and z
  (2 and 5 mm) or removed (what a loss looks like);

so that placement, occlusion, sensitivity per axis and the absent reading
are known before any sensor model is built. No noise is applied: this is
the ideal ray, the upper bound of what the candidate can see.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/outcome_sensing/optical_geometry.py

Result: results/outcome_sensing/optical_geometry.json.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import tempfile
from typing import Any

from grasping_simulation import experimental_scenarios, scenes
import mujoco

OUTPUT = Path('results/outcome_sensing/optical_geometry.json')
DISPLACEMENTS_M = (0.002, 0.005)
SWEEP_STEPS = 21
# A beam whose reading changes by less than this for a displacement does
# not observe that axis (ray-cast arithmetic noise is far below it).
OBSERVED_M = 1e-4
# Rotation taking the site's z axis to -x and to -y (w, x, y, z).
TO_MINUS_X = (math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)
TO_MINUS_Y = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)
UP = (1.0, 0.0, 0.0, 0.0)
# The axis no finger covers: Franka closes along y, Robotiq along x.
FREE_AXIS = {'franka_hand': 'x', 'robotiq_2f85': 'y'}


@dataclass(frozen=True)
class Beam:
    """A candidate beam: a world-fixed site and the direction of its ray."""

    name: str
    kind: str  # 'displacement' or 'presence'
    position: tuple[float, float, float]
    quat: tuple[float, float, float, float]
    description: str


def beams(gripper: str) -> list[Beam]:
    """Return the candidate beams for ``gripper`` (positions in the world frame)."""
    height = scenes.GRIPPERS[gripper].grasp_height
    free = FREE_AXIS[gripper]
    offset = (0.010, 0.0, 0.020) if free == 'x' else (0.0, 0.010, 0.020)
    side = (0.100, 0.0, height) if free == 'x' else (0.0, 0.100, height)
    side_quat = TO_MINUS_X if free == 'x' else TO_MINUS_Y
    return [
        Beam(
            'below_offset',
            'displacement',
            offset,
            UP,
            f'from the floor, 10 mm off the support axis along {free}, upward',
        ),
        Beam('below_centre', 'displacement', (0.0, 0.0, 0.020), UP, 'from the floor, on axis'),
        Beam(
            'side_free',
            'displacement',
            side,
            side_quat,
            f'horizontal at the grasp height, along -{free} (the face no finger covers)',
        ),
        Beam(
            'side_free_low',
            'presence',
            (side[0], side[1], height - 0.020),
            side_quat,
            f'horizontal 20 mm below the grasp height, along -{free}',
        ),
    ]


def _scene(
    gripper: str, object_name: str, directory: Path, candidates: list[Beam]
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    path = scenes.write_scene(
        gripper,
        object_name,
        directory,
        None,
        'force_pid',
        removable_support=True,
        support='anchored',
    )
    spec = mujoco.MjSpec.from_file(str(path))
    for beam in candidates:
        spec.worldbody.add_site(name=f'study_{beam.name}', pos=beam.position, quat=beam.quat)
        sensor = spec.add_sensor(
            name=f'study_{beam.name}',
            type=mujoco.mjtSensor.mjSENS_RANGEFINDER,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=f'study_{beam.name}',
        )
        sensor.intprm[0] = 1 << int(mujoco.mjtRayDataField.mjRAYDATA_DIST)  # data="dist"
    model = spec.compile()
    return model, mujoco.MjData(model)


def _readings(
    model: mujoco.MjModel, data: mujoco.MjData, candidates: list[Beam]
) -> dict[str, float]:
    mujoco.mj_forward(model, data)
    return {b.name: float(data.sensor(f'study_{b.name}').data[0]) for b in candidates}


def _open(model: mujoco.MjModel, data: mujoco.MjData, gripper: str) -> None:
    mujoco.mj_resetData(model, data)
    for joint, position in scenes.GRIPPERS[gripper].open_positions:
        data.joint(joint).qpos[0] = position


def _finger_sweep(
    model: mujoco.MjModel, data: mujoco.MjData, gripper: str, candidates: list[Beam]
) -> dict[str, list[float]]:
    """Return each beam's readings with the object removed, fingers open to closed."""
    hits: dict[str, list[float]] = {b.name: [] for b in candidates}
    actuated = scenes.GRIPPERS[gripper].interface_joints
    for step in range(SWEEP_STEPS):
        _open(model, data, gripper)
        data.joint('object_joint').qpos[:3] = (5.0, 5.0, 0.5)  # far from everything
        for name in actuated:
            low, high = model.joint(name).range
            data.joint(name).qpos[0] = low + (high - low) * step / (SWEEP_STEPS - 1)
        if gripper == 'robotiq_2f85':
            _robotiq_linkage(model, data)
        for name, value in _readings(model, data, candidates).items():
            hits[name].append(value)
    return hits


def _robotiq_linkage(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Follow the driver with both fingers' linkage (equality constraints), kinematically."""
    driver = float(data.joint('left_driver_joint').qpos[0])
    for name in ('right_driver_joint', 'left_coupler_joint', 'right_coupler_joint'):
        if name in [model.joint(i).name for i in range(model.njnt)]:
            data.joint(name).qpos[0] = driver if 'driver' in name else 0.0
    for prefix in ('left', 'right'):
        for joint, sign in (('spring_link_joint', 1.0), ('follower_joint', -1.0)):
            name = f'{prefix}_{joint}'
            if name in [model.joint(i).name for i in range(model.njnt)]:
                data.joint(name).qpos[0] = sign * driver


def study(gripper: str, object_name: str, directory: Path) -> dict[str, object]:
    """Return the study of one gripper and object."""
    candidates = beams(gripper)
    model, data = _scene(gripper, object_name, directory, candidates)
    _open(model, data, gripper)
    rest = _readings(model, data, candidates)
    placed = data.joint('object_joint').qpos[:3].copy()
    response: dict[str, dict[str, float]] = {b.name: {} for b in candidates}
    for axis, index in (('x', 0), ('y', 1), ('z', 2)):
        for size in DISPLACEMENTS_M:
            for sign in (1.0, -1.0):
                _open(model, data, gripper)
                data.joint('object_joint').qpos[:3] = placed
                data.joint('object_joint').qpos[index] += sign * size
                moved = _readings(model, data, candidates)
                for name, value in moved.items():
                    key = f'{axis}{"+" if sign > 0 else "-"}{size * 1000:g}mm'
                    response[name][key] = value - rest[name] if value >= 0 else math.nan
    _open(model, data, gripper)
    data.joint('object_joint').qpos[:3] = (5.0, 5.0, 0.5)
    absent = _readings(model, data, candidates)
    sweep = _finger_sweep(model, data, gripper, candidates)
    result: dict[str, object] = {}
    for beam in candidates:
        changes = response[beam.name]
        observed = sorted(
            {
                key[0]
                for key, change in changes.items()
                if not math.isnan(change) and abs(change) > OBSERVED_M
            }
        )
        hits_fingers = [v for v in sweep[beam.name] if v >= 0]
        # Occlusion: a finger between the sensor and the object's surface.
        occluding = [v for v in hits_fingers if rest[beam.name] < 0 or v < rest[beam.name] - 1e-3]
        result[beam.name] = {
            'rest_m': rest[beam.name],
            'absent_m': absent[beam.name],
            'response_m': changes,
            'observed_axes': observed,
            'gripper_behind_object': bool(hits_fingers) and not occluding,
            'fingers_occlude': bool(occluding),
            'gripper_readings_m': sorted({round(v, 4) for v in hits_fingers}),
        }
    return result


def main(argv: Sequence[str] | None = None) -> int:
    """Run the study and write the result."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args(argv)
    scenarios = experimental_scenarios.load_scenarios(
        experimental_scenarios.DEFAULT_FILE.with_name('experimental_scenarios_v2.yaml')
    )
    objects = [o for o in scenarios.splits['development'] if o not in scenarios.exclusions]
    report: dict[str, Any] = {
        'schema': 'optical-geometry-study/1',
        'scenarios': scenarios.version,
        'split': 'development',
        'beams': {g: [b.__dict__ for b in beams(g)] for g in scenarios.grippers},
        'results': {},
    }
    with tempfile.TemporaryDirectory() as directory:
        for gripper in scenarios.grippers:
            report['results'][gripper] = {
                name: study(gripper, name, Path(directory)) for name in objects
            }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=1, sort_keys=True, allow_nan=True) + '\n')
    for gripper, objects_result in report['results'].items():
        for beam in beams(gripper):
            rows = [r[beam.name] for r in objects_result.values()]
            returns = sum(r['rest_m'] >= 0 for r in rows)
            axes = {a: sum(a in r['observed_axes'] for r in rows) for a in 'xyz'}
            occluded = sum(r['fingers_occlude'] for r in rows)
            absent = sorted({round(r['absent_m'], 3) for r in rows})
            print(
                f'{gripper:13} {beam.name:14} returns {returns}/{len(rows)}; '
                f'objects whose x/y/z shift changes the reading {axes}; '
                f'fingers occlude {occluded}; absent reading {absent}'
            )
    return 0


if __name__ == '__main__':
    sys.exit(main())

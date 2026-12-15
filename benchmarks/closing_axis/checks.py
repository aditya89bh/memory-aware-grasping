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
Closing-axis observability, rotation and fault checks (05D C08, C09).

**Development-only design checks, not acceptance.** Every case is declared
here before it was run (``observability_cases``, ``fault_cases``); every
result is recorded, successful or not. Nothing is tuned to them, and they
are not the formal validation (which uses its own trials and seeds and is
declared, not run, in 05D C10).

A trial (headless, ``force_pid`` scene with the 05B bench and the 05D
candidate beams, ``closing_axis_sensors``):

| time (s) | phase | task event |
|---|---|---|
| 0.0 - 0.5 | object on the support, fingers open | reference window 0.2 - 0.5 |
| 0.5 - 2.0 | the hold closes (feasibility.Hold: frozen hold effort) | |
| 2.0 | the support's collisions are removed | support removed |
| 2.0 - 2.5 | held | |
| 2.5 - 3.5 | the declared wrench on the object's centre of mass | load start / end |
| 3.5 - 4.0 | no load | trial end |

The bench samples every beam at 100 Hz through the sensor model
(``HeadlessBench``: rays only). The candidate monitor
(``closing_axis.MONITOR_VERSION``, recorded in every summary: 0.1 for
C08, then 0.2) gets only those observations, the task
events and, as supplementary evidence, the aperture the application
observes (Franka: the sum of the finger joints; Robotiq: the driver
joint). For comparison ``bench-laser-retention/1`` (05B/05C) gets the two
05B beams. **Offline only**, criterion v2 classifies the trial from the
simulator's object poses at the phase endpoints; no monitor sees it.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/closing_axis/checks.py observability --output results/closing_axis/checks
    python benchmarks/closing_axis/checks.py faults --output results/closing_axis/checks
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Callable, Sequence
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import tempfile
from typing import Any

import feasibility
from feasibility import CLOSING, FREE, Hold, world
from grasping_control.experimental.outcome import closing_axis, criterion
from grasping_control.experimental.outcome.closing_axis import JointSample
from grasping_control.experimental.outcome.criterion import SensorSpec, TaskEvents
from grasping_control.experimental.outcome.observation import SensorObservation
from grasping_simulation import closing_axis_sensors, evaluation, retention_sensors, scenes
import mujoco
import numpy as np

SCHEMA = 'closing-axis-checks/1'
OUTPUT = Path('results/closing_axis/checks')
EVENTS = TaskEvents(0.2, 0.5, 2.0, 2.5, 3.5, 4.0)
OPEN_TARGET = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}
# Sensor-noise seeds of these checks: their own range, not 05B/05C's and
# not the formal validation's (declared in C10).
SEED_BASE = {'observability': 54_000, 'faults': 55_000}
TWIST_PRELOAD_N = 5.0  # as the 05C twist perturbations
OCCLUDER_DISTANCE_M = 0.060
OCCLUDER_HALF_SIZE_M = (0.008, 0.008, 0.001)


@dataclass(frozen=True)
class CheckCase:
    """A declared check trial."""

    case_id: str
    suite: str
    gripper: str
    object_name: str
    load: str
    force: tuple[float, float, float] = (0.0, 0.0, 0.0)  # (closing, free, vertical), N
    torque: tuple[float, float, float] = (0.0, 0.0, 0.0)  # about (closing, free, vertical), N m
    empty: bool = False
    occluder: str = ''  # a beam name: a plate across it from the start
    fault: str = ''  # an offline observation fault (``FAULTS``)
    purpose: str = ''


def development_objects() -> list[str]:
    """Return the 15 development objects (scenario set v2, exclusions removed)."""
    return sorted(feasibility.development_objects())


# ---------------------------------------------------------------- declarations

OBSERVABILITY_LOADS: tuple[tuple[str, tuple[float, float, float], str], ...] = (
    ('none', (0.0, 0.0, 0.0), 'held, nothing applied'),
    ('closing_+10n', (10.0, 0.0, 0.0), 'small closing-axis push'),
    ('closing_-10n', (-10.0, 0.0, 0.0), 'small closing-axis push, other direction'),
    ('closing_+30n', (30.0, 0.0, 0.0), 'near the Franka back-drive threshold'),
    ('closing_-30n', (-30.0, 0.0, 0.0), 'near the threshold, other direction'),
    ('closing_+50n', (50.0, 0.0, 0.0), 'excessive closing-axis displacement'),
    ('closing_-50n', (-50.0, 0.0, 0.0), 'excessive, other direction'),
    ('combined_15n', (15.0, 15.0, -15.0), 'combined multi-axis load'),
    ('combined_25n', (25.0, 25.0, -25.0), 'combined multi-axis load, larger'),
    ('down_80n', (0.0, 0.0, -80.0), 'object loss'),
)


def observability_cases() -> list[CheckCase]:
    """Return the C08 cases: every development object, both grippers, plus empty closures."""
    cases = []
    for gripper in feasibility.FEASIBILITY_OBJECTS:
        for name in development_objects():
            for label, force, purpose in OBSERVABILITY_LOADS:
                cases.append(
                    CheckCase(
                        f'observability/{gripper}/{name}/{label}',
                        'observability',
                        gripper,
                        name,
                        label,
                        force=force,
                        purpose=purpose,
                    )
                )
        for name in ('box_s030_h050_m0080_f100', 'cylinder_d70'):
            cases.append(
                CheckCase(
                    f'observability/{gripper}/{name}/empty',
                    'observability',
                    gripper,
                    name,
                    'empty',
                    empty=True,
                    purpose='empty closure: no object between the fingers',
                )
            )
    return cases


FAULT_OBJECTS = (
    'box_s030_h050_m0080_f100',
    'box_s050_h050_m0080_f050',
    'cyl_s040_h060_m0050_f100',
    'cylinder_d70',
    'sph_s040_h040_m0100_f080',
)
ROTATION_LOADS: tuple[
    tuple[str, tuple[float, float, float], tuple[float, float, float], str], ...
] = (
    ('tilt_0p1nm', (0.0, 0.0, -TWIST_PRELOAD_N), (0.1, 0.0, 0.0), 'tilt, centre expected within'),
    ('tilt_0p2nm', (0.0, 0.0, -TWIST_PRELOAD_N), (0.2, 0.0, 0.0), 'tilt'),
    ('tilt_0p3nm', (0.0, 0.0, -TWIST_PRELOAD_N), (0.3, 0.0, 0.0), 'tilt, larger'),
    (
        'tilt_0p2nm_closing_30n',
        (30.0, 0.0, -TWIST_PRELOAD_N),
        (0.2, 0.0, 0.0),
        'rotation and closing translation',
    ),
    ('yaw_0p5nm', (0.0, 0.0, -TWIST_PRELOAD_N), (0.0, 0.0, 0.5), 'yaw (symmetric objects)'),
    ('free_tilt_0p2nm', (0.0, 0.0, -TWIST_PRELOAD_N), (0.0, 0.2, 0.0), 'tilt about the free axis'),
)
# Offline observation faults, applied to a trial's recorded observations.
FAULTS = (
    'pair_beam_missing',
    'pair_beam_outage_0p3s',
    'pair_beam_delayed_0p3s',
    'pair_calibration_mismatch',
    'pair_beam_frozen',
    'mirror_missing',
)


def fault_cases() -> list[CheckCase]:
    """Return the C09 cases: rotation loads, beam obstructions and offline faults."""
    cases = []
    for gripper in feasibility.FEASIBILITY_OBJECTS:
        for name in FAULT_OBJECTS:
            for label, force, torque, purpose in ROTATION_LOADS:
                cases.append(
                    CheckCase(
                        f'faults/{gripper}/{name}/{label}',
                        'faults',
                        gripper,
                        name,
                        label,
                        force=force,
                        torque=torque,
                        purpose=purpose,
                    )
                )
            beams = [b.name for b in closing_axis_sensors.BEAMS[gripper]]
            for beam in beams:
                for label, force in (
                    ('none', (0.0, 0.0, 0.0)),
                    ('closing_+50n', (50.0, 0.0, 0.0)),
                ):
                    cases.append(
                        CheckCase(
                            f'faults/{gripper}/{name}/occluded_{beam}/{label}',
                            'faults',
                            gripper,
                            name,
                            label,
                            force=force,
                            occluder=beam,
                            purpose=f'plate across {beam} from the start',
                        )
                    )
            for fault in FAULTS:
                if fault.startswith('pair') and gripper not in closing_axis_sensors.PAIRS:
                    continue
                for label, force in (
                    ('none', (0.0, 0.0, 0.0)),
                    ('closing_+50n', (50.0, 0.0, 0.0)),
                ):
                    cases.append(
                        CheckCase(
                            f'faults/{gripper}/{name}/{fault}/{label}',
                            'faults',
                            gripper,
                            name,
                            label,
                            force=force,
                            fault=fault,
                            purpose=f'offline fault {fault}',
                        )
                    )
    return cases


# --------------------------------------------------------------------- trials


def _occluder(spec: mujoco.MjSpec, gripper: str, beam_name: str) -> None:
    """Add a plate across ``beam_name``, in its own body (a rangefinder ignores the world)."""
    beam = {b.name: b for b in closing_axis_sensors.all_beams(gripper)}[beam_name]
    direction = closing_axis_sensors.beam_direction(beam)
    centre = [p + OCCLUDER_DISTANCE_M * d for p, d in zip(beam.position, direction, strict=True)]
    body = spec.worldbody.add_body(name=f'check_occluder_{beam_name}', pos=centre, quat=beam.quat)
    body.add_geom(
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=list(OCCLUDER_HALF_SIZE_M),
        contype=0,
        conaffinity=0,
    )


def specs(gripper: str) -> list[SensorSpec]:
    """Return the bench calibration: every beam's sensor spec."""
    model = retention_sensors.LaserModel()
    return [
        SensorSpec(
            closing_axis_sensors.sensor_id(gripper, beam.name),
            closing_axis_sensors.calibration_version(beam.name),
            model.range_min_m,
            model.range_max_m,
        )
        for beam in closing_axis_sensors.all_beams(gripper)
    ]


def layout(gripper: str) -> closing_axis.BenchLayout:
    """Return the candidate monitor's layout from the calibration."""
    return closing_axis.layout_from_records(gripper, [asdict(s) for s in specs(gripper)])


def aperture(gripper: str, data: mujoco.MjData) -> float:
    """Return what the application observes of the clamp (supplementary only)."""
    if gripper == 'franka_hand':
        return float(data.joint('finger_joint1').qpos[0] + data.joint('finger_joint2').qpos[0])
    return float(data.joint('left_driver_joint').qpos[0])


def simulate(case: CheckCase, directory: Path, seed: int) -> dict[str, Any]:
    """Run one trial; return its observations, joint samples and offline poses."""
    path = scenes.write_scene(
        case.gripper,
        case.object_name,
        directory,
        None,
        'force_pid',
        bench_sensors=True,
        closing_sensors=True,
    )
    spec = mujoco.MjSpec.from_file(str(path))
    if case.occluder:
        _occluder(spec, case.gripper, case.occluder)
    model = spec.compile()
    data = mujoco.MjData(model)
    for joint, position in scenes.GRIPPERS[case.gripper].open_positions:
        data.joint(joint).qpos[0] = position
    body = model.body('object').id
    qpos = model.jnt_qposadr[model.body_jntadr[body]]
    if case.empty:
        data.qpos[qpos : qpos + 3] = (3.0, 3.0, 0.05)
    mujoco.mj_forward(model, data)
    hold = Hold(model, data, case.gripper)
    hold.target = OPEN_TARGET[case.gripper]
    bench = closing_axis_sensors.HeadlessBench(model, data, case.gripper, case.case_id, seed)
    wrench = np.concatenate([world(case.gripper, case.force), world(case.gripper, case.torque)])
    marks = {'placed': 0.0, 'rest_start': 0.2, 'rest': 0.5, 'held': 2.0, 'pre_load': 2.5}
    marks.update({'load_end': 3.5, 'after': 4.0})
    poses: dict[str, tuple[list[float], list[float]]] = {}
    joints: list[JointSample] = []
    speeds: list[float] = []
    next_joint = 0.0
    removed = False
    previous = data.xpos[body].copy()
    steps = round(EVENTS.trial_end / model.opt.timestep) + 1
    for _ in range(steps):
        now = float(data.time)
        for mark, at in marks.items():
            if mark not in poses and now + 1e-9 >= at:
                poses[mark] = (
                    [float(v) for v in data.xpos[body]],
                    [float(v) for v in data.xquat[body]],
                )
        bench.sample()
        if now + 1e-9 >= next_joint:
            joints.append(JointSample(round(now, 6), aperture(case.gripper, data)))
            next_joint = now + 0.01
        if now >= EVENTS.reference_end:
            hold.target = feasibility.CLOSED_CTRL[case.gripper]
        if now >= EVENTS.support_removed and not removed:
            support = model.geom('pedestal').id
            model.geom_contype[support] = 0
            model.geom_conaffinity[support] = 0
            removed = True
        loaded = EVENTS.load_start <= now < EVENTS.load_end
        data.xfrc_applied[body] = wrench if loaded else 0.0
        hold.step(1)
        if EVENTS.reference_end <= now <= EVENTS.support_removed:
            speeds.append(float(np.linalg.norm(data.xpos[body] - previous)) / model.opt.timestep)
        previous = data.xpos[body].copy()
    return {'records': bench.records, 'joints': joints, 'poses': poses, 'speeds': speeds}


def reference_v2(poses: dict[str, Any], speeds: Sequence[float], empty: bool) -> dict[str, Any]:
    """Return criterion v2's classification from the simulator's poses (offline only)."""
    if empty:
        return {'classification': 'empty_closure', 'measurements': {}}

    def position(mark: str) -> np.ndarray:  # type: ignore[type-arg]
        return np.array(poses[mark][0])

    def moved(a: str, b: str) -> float:
        return float(np.linalg.norm(position(b) - position(a)))

    measurements = {
        evaluation.PLACEMENT_ERROR: moved('placed', 'rest'),
        evaluation.PLACEMENT_TILT: feasibility.tilt_deg(poses['placed'][1], poses['rest'][1]),
        evaluation.REST_MOTION: moved('rest_start', 'rest'),
        evaluation.GRASP_DISPLACEMENT: moved('rest', 'held'),
        evaluation.REMOVAL_DISPLACEMENT: moved('held', 'pre_load'),
        evaluation.LOAD_DISPLACEMENT: moved('pre_load', 'load_end'),
        evaluation.POST_LOAD_DISPLACEMENT: moved('pre_load', 'after'),
        evaluation.LOAD_APPLIED: 1.0,
        evaluation.LOAD_WINDOW: EVENTS.load_end - EVENTS.load_start,
        evaluation.GRASP_PEAK_SPEED: max(speeds, default=0.0),
    }
    result = evaluation.classify_retention_v2(measurements, evaluation.RetentionCriteriaV2())
    rotation = feasibility.tilt_deg(poses['pre_load'][1], poses['after'][1])
    return {
        'classification': result.classification.value,
        'reason': result.reason,
        'measurements': measurements,
        'rotation_deg_offline': rotation,
    }


def apply_fault(fault: str, gripper: str, records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Return the recorded observations with an offline fault injected."""
    if not fault:
        return records
    pair = closing_axis_sensors.PAIRS.get(gripper, ('', ''))
    target = closing_axis_sensors.sensor_id(gripper, pair[1])
    mirror = closing_axis_sensors.sensor_id(gripper, 'laser_bottom_mirror')
    result = []
    frozen: float | None = None
    for record in records:
        row = dict(record)
        if fault == 'mirror_missing' and row['sensor_id'] == mirror:
            continue
        if row['sensor_id'] == target:
            stamp = float(row['stamp'])
            if fault == 'pair_beam_missing':
                continue
            if fault == 'pair_beam_outage_0p3s' and 3.0 <= stamp < 3.3:
                row.update(value=math.nan, uncertainty=math.nan, validity='dropout')
            if (
                fault == 'pair_beam_delayed_0p3s'
                and float(row['published']) + 0.3 > EVENTS.trial_end
            ):
                continue  # delivered after the decision: not available to the monitor
            if fault == 'pair_calibration_mismatch':
                row['calibration_version'] = 'closing-axis-bench-calibration/0'
            if fault == 'pair_beam_frozen':
                if stamp <= EVENTS.reference_end and row['validity'] == 'valid':
                    frozen = float(row['value'])
                elif frozen is not None and stamp > EVENTS.reference_end:
                    row.update(value=frozen, validity='valid', uncertainty=7.6e-5)
        result.append(row)
    return result


def observations(records: Sequence[dict[str, Any]]) -> list[SensorObservation]:
    """Return the monitor's input: the records as observations."""
    return [SensorObservation.from_record(r) for r in records]


def run_case(case: CheckCase, directory: Path, seed: int) -> dict[str, Any]:
    """Run, assess and classify one case."""
    trial = simulate(case, directory, seed)
    records = apply_fault(case.fault, case.gripper, trial['records'])
    seen = observations(records)
    candidate = closing_axis.assess(seen, EVENTS, layout(case.gripper), joints=trial['joints'])
    old_specs = [
        s for s in specs(case.gripper) if s.sensor_id.endswith(('/laser_bottom', '/laser_side'))
    ]
    old = criterion.assess(
        [o for o in seen if o.sensor_id in {s.sensor_id for s in old_specs}], EVENTS, old_specs
    )
    reference = reference_v2(trial['poses'], trial['speeds'], case.empty)
    joints = trial['joints']
    return {
        'case': asdict(case),
        'seed': seed,
        'reference_v2': reference,
        'candidate': candidate.to_record(),
        'bench_laser_retention_1': old.to_record(),
        'aperture_range': [min(j.aperture_m for j in joints), max(j.aperture_m for j in joints)],
        'offline_displacement_closing_free_vertical_m': _components(case.gripper, trial['poses']),
    }


def _components(gripper: str, poses: dict[str, Any]) -> list[float]:
    """Return the object's centre displacement from rest to the load's end per axis (offline)."""
    start, end = np.array(poses['rest'][0]), np.array(poses['load_end'][0])
    delta = end - start
    return [float(delta[CLOSING[gripper]]), float(delta[FREE[gripper]]), float(delta[2])]


def reference_group(classification: str) -> str:
    """Return how a v2 classification counts: success, failure, or excluded."""
    if classification == 'retained':
        return 'success'
    if classification in ('invalid_evaluation', 'invalid_placement', 'empty_closure'):
        return classification
    return 'failure'


def summarise(rows: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Return the confusion of each monitor against v2, overall and per gripper and load."""

    def table(select: Callable[[dict[str, Any]], bool], monitor: str) -> dict[str, int]:
        counts: Counter[str] = Counter()
        for row in rows:
            if select(row):
                group = reference_group(row['reference_v2']['classification'])
                counts[f'{group}->{row[monitor]["outcome"]}'] += 1
        return dict(sorted(counts.items()))

    def of(gripper: str, load: str = '', fault: str = '') -> Callable[[dict[str, Any]], bool]:
        def select(row: dict[str, Any]) -> bool:
            case = row['case']
            injected = case['fault'] or case['occluder']
            if case['gripper'] != gripper:
                return False
            if load:
                return bool(case['load'] == load and not injected)
            return not fault or injected == fault

        return select

    summary: dict[str, Any] = {}
    faults = sorted({r['case']['fault'] or r['case']['occluder'] for r in rows} - {''})
    for monitor in ('candidate', 'bench_laser_retention_1'):
        summary[monitor] = {'all': table(lambda _r: True, monitor)}
        for gripper in feasibility.FEASIBILITY_OBJECTS:
            summary[monitor][gripper] = table(of(gripper), monitor)
            loads = sorted({r['case']['load'] for r in rows if r['case']['gripper'] == gripper})
            summary[monitor][f'{gripper}/load'] = {
                load: table(of(gripper, load=load), monitor) for load in loads
            }
            summary[monitor][f'{gripper}/fault'] = {
                fault: table(of(gripper, fault=fault), monitor) for fault in faults
            }
    summary['false_successes'] = {
        monitor: [
            row['case']['case_id']
            for row in rows
            if reference_group(row['reference_v2']['classification']) != 'success'
            and row[monitor]['outcome'] == 'success'
        ]
        for monitor in ('candidate', 'bench_laser_retention_1')
    }
    summary['false_failures'] = {
        monitor: [
            row['case']['case_id']
            for row in rows
            if reference_group(row['reference_v2']['classification']) == 'success'
            and row[monitor]['outcome'] == 'failure'
        ]
        for monitor in ('candidate', 'bench_laser_retention_1')
    }
    return summary


def main(argv: Sequence[str] | None = None) -> int:
    """Run one suite of declared checks and write its rows and summary."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('suite', choices=('observability', 'faults'))
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args(argv)
    declared = observability_cases() if args.suite == 'observability' else fault_cases()
    allowed = set(development_objects())
    if any(c.object_name not in allowed for c in declared):
        raise SystemExit('a check object is not a development object')
    rows = []
    with tempfile.TemporaryDirectory() as directory:
        for index, case in enumerate(declared):
            rows.append(run_case(case, Path(directory), SEED_BASE[args.suite] + index))
            print(
                case.case_id,
                rows[-1]['reference_v2']['classification'],
                rows[-1]['candidate']['outcome'],
                flush=True,
            )
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / f'{args.suite}.jsonl').write_text(
        ''.join(json.dumps(row, sort_keys=True) + '\n' for row in rows)
    )
    report = {
        'schema': SCHEMA,
        'suite': args.suite,
        'cases': len(rows),
        'monitor': closing_axis.MONITOR_VERSION,
        'monitor_parameters_sha256': closing_axis.MonitorParameters().digest(),
        'sensor_set': closing_axis_sensors.SENSOR_SET_VERSION,
        'summary': summarise(rows),
    }
    (args.output / f'{args.suite}_summary.json').write_text(json.dumps(report, indent=1) + '\n')
    print(json.dumps(report['summary']['false_successes'], indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())

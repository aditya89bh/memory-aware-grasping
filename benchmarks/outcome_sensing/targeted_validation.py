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
Targeted failure validation of the bench laser confirmation (05C).

**Development only; the reserved split is never read.** The C08 validation
(validate.py) exercised the failure path lightly: 7 reference-valid
failures. This harness declares and runs a validation aimed at failures,
``bench-laser-failure-validation/1``, with the same separation as C08
(validate.run_trial): the criterion ``bench-laser-retention/1`` sees only
the bench's observations and task events; criterion v2 and the evaluator's
trajectory summary are written to separate files and compared offline.

Two steps, each its own command, in this order:

``design-pilot``
    Choose the perturbation magnitudes. Runs candidate perturbations on a
    few development objects **with the bench lasers off**: there is no
    sensor observation and no bench verdict, so nothing about the sensor
    can steer the choice. Only criterion v2's classification is recorded.
    The pilot's trials are not validation trials.

``run``
    The declared validation (``PROTOCOL``): every development object of each
    gripper under the chosen perturbations, plus empty closures and the
    occluder fault-injection runs. Missing, delayed and invalid observations
    are derived offline by analyse_targeted.py from the recordings.

Perturbations are external loads on the object, applied by the evaluator's
wrench plugin like every scenario load (force in the world frame, turned
into the object's frame at the start of the load; a torque about the
object's centre of mass likewise). They are physically plausible
disturbances of a held object: a heavy downward pull, a push along the
pads, a push along the closing axis, a twist. The controller is the frozen
adaptive controller 1.0.0 with a seeded initial effort of the collection
grid, as in C08; nothing else changes.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=84 python benchmarks/outcome_sensing/targeted_validation.py \
        design-pilot --output results/outcome_sensing/targeted_validation/design_pilot
    ROS_DOMAIN_ID=84 python benchmarks/outcome_sensing/targeted_validation.py \
        run --output results/outcome_sensing/targeted_validation
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import dataclass, replace
import importlib.util
import json
from pathlib import Path
import random
import sys
import zlib

from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.policy import ADAPTIVE
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.capabilities import load_capabilities
from grasping_control.experimental.outcome.criterion import CriterionParameters
from grasping_simulation import retention_sensors
from grasping_simulation.experimental_scenarios import Load, load_scenarios, Scenario, V2_FILE
import rclpy

HERE = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location('outcome_sensing_validate', HERE / 'validate.py')
assert _SPEC is not None and _SPEC.loader is not None
validate = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = validate
_SPEC.loader.exec_module(validate)
bench = validate.bench
retention = validate.retention

VALIDATION = 'bench-laser-failure-validation/1'
PILOT = 'bench-laser-failure-validation/1/design-pilot'
PILOT_SEED = 6001
EFFORT_SEED = 6002
SENSING_SEED = 6003
# World axes of each bench (retention_sensors): the free axis carries both
# beams' offsets; the fingers close along the other horizontal axis.
FREE_AXIS = {'franka_hand': 0, 'robotiq_2f85': 1}
CLOSING_AXIS = {'franka_hand': 1, 'robotiq_2f85': 0}


@dataclass(frozen=True)
class Perturbation:
    """A declared disturbance of the held object: its family and magnitude."""

    family: str
    magnitude: float  # N for forces, N*m for torques

    @property
    def name(self) -> str:
        """Return the load name, e.g. ``down_40n`` or ``tilt_0n5m``."""
        unit = 'nm' if self.family in TORQUES else 'n'
        value = f'{self.magnitude:g}'.replace('.', 'p')
        return f'{self.family}_{value}{unit}'

    def load(self, gripper: str) -> Load:
        """Return the external load on ``gripper``'s bench."""
        force = [0.0, 0.0, 0.0]
        torque = [0.0, 0.0, 0.0]
        if self.family == 'down':
            force[2] = -self.magnitude
        elif self.family == 'free':
            force[FREE_AXIS[gripper]] = self.magnitude
        elif self.family == 'closing':
            force[CLOSING_AXIS[gripper]] = self.magnitude
        elif self.family == 'tilt':  # about the closing axis: the pads' pivot
            force[2] = -TWIST_PRELOAD_N
            torque[CLOSING_AXIS[gripper]] = self.magnitude
        elif self.family == 'yaw':  # about the vertical
            force[2] = -TWIST_PRELOAD_N
            torque[2] = self.magnitude
        else:
            raise ValueError(f'unknown perturbation family {self.family!r}')
        return Load(self.name, (force[0], force[1], force[2]), False, (*torque,))  # type: ignore[arg-type]


TORQUES = ('tilt', 'yaw')
# A twist acts together with the scenario set's reference load (5 N down):
# the object is twisted while loaded, and criterion v2 records that load.
TWIST_PRELOAD_N = 5.0
# Candidates of the design pilot, spanning the scenario loads (2.5-10 N) up
# to several times the hold's friction capacity.
PILOT_CANDIDATES = tuple(
    Perturbation(family, magnitude)
    for family, magnitudes in (
        ('down', (20.0, 40.0, 80.0)),
        ('free', (10.0, 20.0, 40.0)),
        ('closing', (10.0, 20.0, 40.0)),
        ('tilt', (0.25, 0.5, 1.0)),
        ('yaw', (0.25, 0.5, 1.0)),
    )
    for magnitude in magnitudes
)
PILOT_OBJECTS = 3  # per gripper, drawn with PILOT_SEED from the development objects


def development_objects(gripper: str) -> list[str]:
    """Return the gripper's development objects (scenario set v2, exclusions removed)."""
    return sorted({s.object_name for s in validate.development_scenarios(gripper)})


def pilot_objects(gripper: str) -> list[str]:
    """Return the design pilot's objects for ``gripper``."""
    objects = development_objects(gripper)
    return sorted(random.Random(f'{PILOT_SEED}:{gripper}').sample(objects, PILOT_OBJECTS))


def perturbed(scenario: Scenario, perturbation: Perturbation, tag: str = '') -> Scenario:
    """Return ``scenario`` (first repetition, nominal placement) under ``perturbation``."""
    load = perturbation.load(scenario.gripper)
    base = scenario.scenario_id.rsplit('/', 1)[0]
    return replace(scenario, scenario_id=f'{base}/{load.name}{tag}', load=load)


def reference_scenario(gripper: str, object_name: str) -> Scenario:
    """Return the object's development scenario with the reference load, repetition 0."""
    scenario: Scenario
    for scenario in validate.development_scenarios(gripper):
        if scenario.object_name == object_name and scenario.load.reference:
            return scenario
    raise KeyError(f'{gripper}/{object_name}')


def _pilot_trial(
    roles: object,
    scenarios: object,
    gripper: str,
    object_name: str,
    perturbation: Perturbation,
    effort: float,
) -> dict[str, object]:
    scenario = perturbed(reference_scenario(gripper, object_name), perturbation)
    criteria = retention.criteria_v2_of(scenarios, scenario)
    _, evaluation, _, problem = bench.run_scenario(roles, scenario, criteria)
    record = json.loads(evaluation.to_json())
    return {
        'gripper': gripper,
        'object_name': object_name,
        'family': perturbation.family,
        'magnitude': perturbation.magnitude,
        'load': scenario.load.name,
        'force_n': scenario.load.force_n,
        'torque_nm': scenario.load.torque_nm,
        'initial_effort': effort,
        'classification': record['classification'],
        'reason': record['reason'],
        'measurements': record['measurements'],
        'problem': problem,
    }


def design_pilot(output: Path, grippers: Sequence[str]) -> int:
    """Run the candidate perturbations with the bench lasers off; record v2 only."""
    output.mkdir(parents=True, exist_ok=True)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    config = load_adaptive_config(catalog, bench.DEFAULT_ADAPTIVE_CONFIG)
    rows: list[dict[str, object]] = []
    rclpy.init()
    try:
        for gripper in grippers:
            effort = config.controllers[(gripper, bench.BACKEND)].contact_effort.value
            for object_name in pilot_objects(gripper):
                pending = list(PILOT_CANDIDATES)
                while pending:
                    # A lost object can leave the fingers past their range, so
                    # that the release is refused: the next trial gets a new launch.
                    with retention.simulation(
                        gripper, object_name, output / 'launch.log', 'anchored', []
                    ):
                        roles = bench.start_roles(
                            gripper, object_name, ADAPTIVE, bench.DEFAULT_ADAPTIVE_CONFIG
                        )
                        try:
                            while pending:
                                perturbation = pending.pop(0)
                                row = _pilot_trial(
                                    roles, scenarios, gripper, object_name, perturbation, effort
                                )
                                rows.append(row)
                                validate._append(output / 'pilot.jsonl', row)
                                print(
                                    f'{gripper}/{object_name}/{row["load"]}: '
                                    f'{row["classification"]}'
                                    + (f'; {row["problem"]}' if row['problem'] else '')
                                )
                                if row['problem']:
                                    break
                        finally:
                            roles.close()
    finally:
        rclpy.utilities.try_shutdown()
    summary = {
        'pilot': PILOT,
        'bench_lasers': False,
        'seed': PILOT_SEED,
        'objects': {g: pilot_objects(g) for g in grippers},
        'candidates': [p.name for p in PILOT_CANDIDATES],
        'trials': len(rows),
        'metadata': run_metadata(
            [Path(V2_FILE), bench.DEFAULT_ADAPTIVE_CONFIG],
            seed=PILOT_SEED,
            repository=validate.REPOSITORY,
            extra={'harness': 'benchmarks/outcome_sensing/targeted_validation.py', 'role': PILOT},
        ),
    }
    (output / 'pilot_summary.json').write_text(
        json.dumps(summary, indent=2, default=str) + '\n', encoding='utf-8'
    )
    return 0


# ---------------------------------------------------------------------------
# The declared validation (PROTOCOL). Magnitudes come from the design pilot
# (results/outcome_sensing/targeted_validation/design_pilot); everything
# below was fixed before any validation trial ran.

FAILURE_CLASSES = frozenset(
    {
        'lost_during_grasp',
        'lost_during_support_removal',
        'lost_during_load',
        'excessive_displacement',
    }
)
MIN_FAILING_OBJECTS = 2  # of PILOT_OBJECTS


def choose_perturbations(rows: Sequence[dict[str, object]]) -> dict[str, tuple[Perturbation, ...]]:
    """
    Choose the validation's perturbations from the design pilot (rule fixed beforehand).

    Per gripper and family: the **failing** magnitude is the smallest
    candidate with a reference-valid v2 failure on at least
    ``MIN_FAILING_OBJECTS`` of the pilot objects (the largest candidate if
    none reaches it); the **boundary** magnitude is the candidate just below
    it, where small displacements and retained trials near the 5 mm
    tolerance are expected. Both are run on every development object.
    """
    chosen: dict[str, tuple[Perturbation, ...]] = {}
    for gripper in sorted({str(r['gripper']) for r in rows}):
        selected: list[Perturbation] = []
        for family in dict.fromkeys(p.family for p in PILOT_CANDIDATES):
            candidates = sorted(p.magnitude for p in PILOT_CANDIDATES if p.family == family)
            failing = candidates[-1]
            for magnitude in candidates:
                objects = {
                    r['object_name']
                    for r in rows
                    if r['gripper'] == gripper
                    and r['family'] == family
                    and r['magnitude'] == magnitude
                    and r['classification'] in FAILURE_CLASSES
                }
                if len(objects) >= MIN_FAILING_OBJECTS:
                    failing = magnitude
                    break
            index = candidates.index(failing)
            if index > 0:
                selected.append(Perturbation(family, candidates[index - 1]))
            selected.append(Perturbation(family, failing))
        chosen[gripper] = tuple(selected)
    return chosen


PILOT_RESULTS = (
    validate.REPOSITORY
    / 'results'
    / 'outcome_sensing'
    / 'targeted_validation'
    / 'design_pilot'
    / 'pilot.jsonl'
)


def declared_perturbations(path: Path = PILOT_RESULTS) -> dict[str, tuple[Perturbation, ...]]:
    """Return the validation's perturbations, chosen from the recorded design pilot."""
    rows = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]
    return choose_perturbations(rows)


PERTURBATIONS: dict[str, tuple[Perturbation, ...]] = {}  # set by run() from the pilot
EMPTY_CLOSURES = 3  # per gripper, objects drawn with EFFORT_SEED
OCCLUDED_OBJECTS = 3  # per gripper and beam, objects drawn with EFFORT_SEED
OCCLUDED_PERTURBATION = 'down'  # with the reference load: one failing, one held


def trial_effort(trial_key: str, gripper: str) -> float:
    """Return the seeded grid effort of a trial (as C08, own seed)."""
    grid: tuple[float, ...] = validate.EFFORT_GRID[gripper]
    return random.Random(f'{EFFORT_SEED}:{trial_key}').choice(grid)


def _drawn(gripper: str, purpose: str, count: int) -> list[str]:
    objects = development_objects(gripper)
    return sorted(random.Random(f'{EFFORT_SEED}:{purpose}:{gripper}').sample(objects, count))


def empty_closure_objects(gripper: str) -> list[str]:
    """Return the objects of the gripper's empty closures."""
    return _drawn(gripper, 'empty', EMPTY_CLOSURES)


def occluded_objects(gripper: str) -> list[str]:
    """Return the objects of the gripper's occluder runs."""
    return _drawn(gripper, 'occluded', OCCLUDED_OBJECTS)


@dataclass(frozen=True)
class PlannedTrial:
    """One trial of the declared validation."""

    scenario: Scenario
    case: dict[str, object]
    occluder: str = ''  # the occluded beam (fault injection), '' for none

    @property
    def launch_key(self) -> tuple[str, str, str]:
        """Return what a launch is shared by: gripper, object, occluder."""
        return (self.scenario.gripper, self.scenario.object_name, self.occluder)


def plan(grippers: Sequence[str], objects: Sequence[str] = ()) -> list[PlannedTrial]:
    """Return every trial of the declared validation, in run order."""
    trials: list[PlannedTrial] = []
    for gripper in grippers:
        chosen = [o for o in development_objects(gripper) if not objects or o in objects]
        for object_name in chosen:
            base = reference_scenario(gripper, object_name)
            for perturbation in PERTURBATIONS[gripper]:
                trials.append(
                    PlannedTrial(
                        perturbed(base, perturbation),
                        {
                            'subset': 'targeted',
                            'case': 'grasp',
                            'mode': 'natural',
                            'family': perturbation.family,
                            'magnitude': perturbation.magnitude,
                        },
                    )
                )
        for object_name in empty_closure_objects(gripper):
            if objects and object_name not in objects:
                continue
            base = reference_scenario(gripper, object_name)
            trials.append(
                PlannedTrial(
                    replace(
                        base,
                        scenario_id=f'{base.scenario_id}/empty',
                        offset_m=validate.EMPTY_OFFSET_M[gripper],
                    ),
                    {
                        'subset': 'targeted',
                        'case': 'empty_closure',
                        'mode': 'natural',
                        'family': 'empty_closure',
                        'magnitude': 0.0,
                    },
                )
            )
        failing = next(p for p in PERTURBATIONS[gripper] if p.family == OCCLUDED_PERTURBATION)
        for beam in retention_sensors.BEAMS[gripper]:
            for object_name in occluded_objects(gripper):
                if objects and object_name not in objects:
                    continue
                base = reference_scenario(gripper, object_name)
                tag = f'/occluded_{beam.name}'
                for scenario, family, magnitude in (
                    (
                        replace(base, scenario_id=f'{base.scenario_id}{tag}'),
                        'reference',
                        float(abs(base.load.force_n[2])),
                    ),
                    (perturbed(base, failing, tag), failing.family, failing.magnitude),
                ):
                    trials.append(
                        PlannedTrial(
                            scenario,
                            {
                                'subset': 'targeted',
                                'case': 'grasp',
                                'mode': 'fault_occluder',
                                'occluder': beam.name,
                                'family': family,
                                'magnitude': magnitude,
                            },
                            beam.name,
                        )
                    )
    return trials


def run(output: Path, grippers: Sequence[str], objects: Sequence[str] = ()) -> int:
    """Run the declared validation; the files are those of validate.py (C08)."""
    PERTURBATIONS.update(declared_perturbations())
    if not all(PERTURBATIONS.get(g) for g in grippers):
        raise SystemExit('the perturbations are not declared')
    # Evaluator files (criterion v2, trajectory summary) in their own directory.
    (output / 'offline').mkdir(parents=True, exist_ok=True)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    config = load_adaptive_config(catalog, bench.DEFAULT_ADAPTIVE_CONFIG)
    trials = plan(grippers, objects)
    metadata = run_metadata(
        [Path(V2_FILE), bench.DEFAULT_ADAPTIVE_CONFIG],
        seed=scenarios.seed,
        repository=validate.REPOSITORY,
        extra={
            'harness': 'benchmarks/outcome_sensing/targeted_validation.py',
            'validation': VALIDATION,
            'role': 'application',
        },
    )
    recorder = TrialRecorder(output / 'application.jsonl', metadata)
    groups: dict[tuple[str, str, str], list[PlannedTrial]] = {}
    for trial in trials:
        groups.setdefault(trial.launch_key, []).append(trial)
    problems: list[str] = []
    launches: list[dict[str, object]] = []
    rclpy.init()
    try:
        for (gripper, object_name, occluder), group in groups.items():
            pending = list(group)
            while pending:
                seed = zlib.crc32(
                    f'{SENSING_SEED}:{gripper}:{object_name}:{occluder}:{len(launches)}'.encode()
                )
                launches.append(
                    {
                        'gripper': gripper,
                        'object': object_name,
                        'occluder': occluder,
                        'sensing_seed': seed,
                    }
                )
                arguments = ['experimental_sensing:=true', f'sensing_seed:={seed}']
                if occluder:
                    arguments.append(f'sensing_occluder:={occluder}')
                with retention.simulation(
                    gripper, object_name, output / 'launch.log', 'anchored', arguments
                ):
                    roles = bench.start_roles(
                        gripper, object_name, ADAPTIVE, bench.DEFAULT_ADAPTIVE_CONFIG
                    )
                    monitor = validate.BenchMonitor(gripper)
                    if not monitor.wait_ready(len(validate.sensor_specs(gripper))):
                        print(f'{gripper}/{object_name}: no bench observations before the trials')
                    try:
                        while pending:
                            trial = pending.pop(0)
                            effort = trial_effort(trial.scenario.scenario_id, gripper)
                            problem, _ = validate.run_trial(
                                roles,
                                monitor,
                                trial.scenario,
                                scenarios,
                                config,
                                effort,
                                {**trial.case, 'launch': len(launches) - 1},
                                recorder,
                                output,
                                print,
                                output / 'offline',
                            )
                            if problem:
                                problems.append(problem)
                                break  # a new launch for the next trial
                    finally:
                        monitor.close()
                        roles.close()
    finally:
        rclpy.utilities.try_shutdown()
    summary = {
        'validation': VALIDATION,
        'criterion': CriterionParameters().to_record(),
        'criterion_sha256': CriterionParameters().digest(),
        'sensor_model': retention_sensors.LaserModel().to_record(),
        'calibration': retention_sensors.CALIBRATION_VERSION,
        'perturbations': {
            g: [
                {
                    'name': p.name,
                    'family': p.family,
                    'magnitude': p.magnitude,
                    'force_n': p.load(g).force_n,
                    'torque_nm': p.load(g).torque_nm,
                }
                for p in PERTURBATIONS[g]
            ]
            for g in grippers
        },
        'empty_closure_objects': {g: empty_closure_objects(g) for g in grippers},
        'occluded_objects': {g: occluded_objects(g) for g in grippers},
        'effort_seed': EFFORT_SEED,
        'effort_grid': validate.EFFORT_GRID,
        'objects': list(objects),
        'trials': len(trials),
        'launches': launches,
        'problems': problems,
        'metadata': metadata,
    }
    (output / 'run.json').write_text(
        json.dumps(summary, indent=2, default=str) + '\n', encoding='utf-8'
    )
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    """Run the design pilot or the declared validation."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    commands = parser.add_subparsers(dest='command', required=True)
    pilot = commands.add_parser('design-pilot', help='choose magnitudes, bench lasers off')
    pilot.add_argument('--output', type=Path, required=True)
    pilot.add_argument('--gripper', action='append', default=[])
    validation = commands.add_parser('run', help='the declared validation')
    validation.add_argument('--output', type=Path, required=True)
    validation.add_argument('--gripper', action='append', default=[])
    validation.add_argument('--object', action='append', default=[], help='restrict (smoke runs)')
    args = parser.parse_args(argv)
    grippers = args.gripper or sorted(FREE_AXIS)
    if args.command == 'design-pilot':
        return design_pilot(args.output, grippers)
    if args.command == 'run':
        return run(args.output, grippers, args.object)
    raise SystemExit(f'unknown command {args.command}')


if __name__ == '__main__':
    sys.exit(main())

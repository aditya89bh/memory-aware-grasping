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
Bounded development validation of the bench laser confirmation (05B C08).

**Development only; the reserved split is never read.** Runs scenario set
v2 development trials through the full ROS 2 and MuJoCo loop with the
EXPERIMENTAL bench lasers (``experimental_sensing:=true``), and records,
per trial and in separate files:

- the bench's observations (``observations.jsonl.gz``) and task events,
  and the independent criterion's verdict (``sensing.jsonl``,
  grasping_control.experimental.outcome.criterion): the confirmation side,
  which never sees evaluator data;
- criterion v2's evaluation (``evaluation_v2.jsonl``) and the evaluator's
  object trajectory summary (``evaluator_offline.jsonl``): **offline only**,
  read by analyse_validation.py to measure agreement, never by the
  criterion or the application;
- the application's trial record (``application.jsonl``).

Policy: the frozen adaptive controller with only the initial (contact)
effort changed, per trial, to a value of the collection grid (05B C10),
chosen with a seeded generator; every other parameter is the frozen
configuration. This gives the range of outcomes (retained, lost,
displaced) the confirmation must distinguish without tuning anything.

Cases: every load of every object in the chosen criterion subset (first
placement repetition), plus one **empty closure** per gripper and subset:
the object placed outside the grasp volume and off both beams, so the
gripper closes on nothing. Invalid-observation cases are derived offline
by analyse_validation.py by **removing** recorded observations (never by
adding or altering any).

Criterion subsets: the development objects of each gripper are split, with
a fixed seed, into ``criterion_development`` (examined first; any change
to the criterion would be made only from it and would get a new criterion
version) and ``criterion_validation`` (assessed afterwards, once).

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=83 python benchmarks/outcome_sensing/validate.py \
        --subset criterion_development --output results/outcome_sensing/validation
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
from dataclasses import replace
import gzip
import importlib.util
import json
from pathlib import Path
import random
import sys
import threading
import time
import zlib

from grasping_control.application.adaptive_config import AdaptiveConfig, load_adaptive_config
from grasping_control.application.policy import ADAPTIVE
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.capabilities import load_capabilities
from grasping_control.experimental.outcome.criterion import (
    assess,
    CriterionParameters,
    SensorSpec,
    TaskEvents,
)
from grasping_control.experimental.outcome.observation import from_message, SensorObservation
from grasping_interfaces.msg import SensorObservation as SensorObservationMessage
from grasping_simulation import retention_sensors
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, V2_FILE
from grasping_simulation.retention_sensor_node import observation_topic
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
_SPEC = importlib.util.spec_from_file_location(
    'adaptive_grasping_benchmark', REPOSITORY / 'benchmarks' / 'adaptive_grasping' / 'benchmark.py'
)
assert _SPEC is not None and _SPEC.loader is not None
bench = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = bench
_SPEC.loader.exec_module(bench)
retention = bench.retention

VALIDATION = 'bench-laser-validation/1'
SUBSETS = ('criterion_development', 'criterion_validation')
SUBSET_SEED = 5081  # fixed before any trial ran
EFFORT_SEED = 5082
SENSING_SEED = 5083
# The 05B collection grid (C10), in each gripper's native effort unit.
EFFORT_GRID = {
    'franka_hand': (16.0, 18.0, 20.0, 22.0, 24.0),
    'robotiq_2f85': (2.0, 2.25, 2.5, 2.75, 3.0),
}
# Empty closure: the object starts here (x, y offset from the grasp point),
# outside the grasp volume along the closing axis and off both beams.
EMPTY_OFFSET_M = {'franka_hand': (0.0, 0.25), 'robotiq_2f85': (0.25, 0.0)}
EVENT_MARGIN_S = 0.05  # observations kept around the trial's events
SENSOR_WAIT_S = 5.0  # wall time to wait for the observations up to trial end
DISPLACEMENT_TOLERANCE_M = 0.005  # for the offline evaluator trajectory summary only


def criterion_subsets(gripper: str, objects: Sequence[str]) -> dict[str, list[str]]:
    """Split ``objects`` into the two criterion subsets with the fixed seed."""
    ordered = sorted(objects)
    random.Random(f'{SUBSET_SEED}:{gripper}').shuffle(ordered)
    half = len(ordered) // 2
    return {SUBSETS[0]: sorted(ordered[:half]), SUBSETS[1]: sorted(ordered[half:])}


def trial_effort(scenario_id: str, gripper: str) -> float:
    """Return the seeded grid effort of a trial."""
    return random.Random(f'{EFFORT_SEED}:{scenario_id}').choice(EFFORT_GRID[gripper])


def sensor_specs(gripper: str) -> list[SensorSpec]:
    """Return the bench sensors' calibration as the criterion expects it."""
    model = retention_sensors.LaserModel()
    return [
        SensorSpec(
            retention_sensors.sensor_id(gripper, beam.name),
            retention_sensors.CALIBRATION_VERSION,
            model.range_min_m,
            model.range_max_m,
        )
        for beam in retention_sensors.BEAMS[gripper]
    ]


def with_initial_effort(config: AdaptiveConfig, gripper: str, effort: float) -> AdaptiveConfig:
    """Return ``config`` with only the gripper's initial (contact) effort changed."""
    key = (gripper, bench.BACKEND)
    frozen = config.controllers[key]
    if not frozen.effort_min <= effort <= frozen.effort_max:
        raise ValueError(f'effort {effort} outside [{frozen.effort_min}, {frozen.effort_max}]')
    parameters = replace(frozen, contact_effort=replace(frozen.contact_effort, value=effort))
    return replace(config, controllers={**config.controllers, key: parameters})


class BenchMonitor:
    """
    The bench's observation recorder: subscribes the bench sensors only.

    Its own node, executor and thread; it has no evaluator topic or client.
    """

    def __init__(self, gripper: str) -> None:
        """Subscribe every bench sensor of ``gripper``."""
        self.node = rclpy.create_node(
            'bench_outcome_monitor', parameter_overrides=[retention.SIM_TIME]
        )
        self._lock = threading.Lock()
        self._received: list[tuple[float, SensorObservation]] = []
        for beam in retention_sensors.BEAMS[gripper]:
            self.node.create_subscription(
                SensorObservationMessage, observation_topic(beam.name), self._on_observation, 200
            )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_observation(self, message: SensorObservationMessage) -> None:
        received = self.node.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            self._received.append((received, from_message(message)))

    def wait_ready(self, sensors: int, timeout: float = 30.0) -> bool:
        """
        Wait (wall time) until every bench sensor has delivered an observation.

        Found on the development subset: the first trial after a launch can
        start before this subscription receives the sensor stream, leaving
        its rest window without observations (the criterion then rightly
        says unknown). Waiting here removes that harness artefact.
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if len({o.sensor_id for _, o in self._received}) >= sensors:
                    return True
            time.sleep(0.05)
        return False

    def between(self, start: float, end: float) -> list[tuple[float, SensorObservation]]:
        """Return the received observations stamped in [start, end]."""
        with self._lock:
            return [(r, o) for r, o in self._received if start <= o.stamp <= end]

    def covered_until(self, stamp: float, sensors: int) -> bool:
        """Return whether every sensor has an observation stamped at or after ``stamp``."""
        with self._lock:
            names = {o.sensor_id for _, o in self._received if o.stamp >= stamp}
        return len(names) >= sensors

    def forget_before(self, stamp: float) -> None:
        """Drop observations stamped before ``stamp``."""
        with self._lock:
            self._received = [(r, o) for r, o in self._received if o.stamp >= stamp]

    def close(self) -> None:
        """Stop spinning and destroy the node."""
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=2.0)
        self.node.destroy_node()  # type: ignore[no-untyped-call]


def _evaluator_summary(roles: object, events: dict[str, float]) -> dict[str, object]:
    """Return the evaluator's object trajectory summary (offline analysis only)."""
    evaluator = roles.evaluator  # type: ignore[attr-defined]
    reference = evaluator.sample_at(events['reference_end'])
    samples = evaluator.samples_between(events['support_removed'], events['trial_end'])
    if reference is None or not samples:
        return {'available': False}
    rows = [(s.stamp, s.position - reference.position) for s in samples]
    norms = [float(np.linalg.norm(delta)) for _, delta in rows]
    first = next(
        (
            stamp
            for (stamp, _), norm in zip(rows, norms, strict=True)
            if norm > DISPLACEMENT_TOLERANCE_M
        ),
        None,
    )
    largest = int(np.argmax(norms))
    return {
        'available': True,
        'max_displacement_m': max(norms),
        'max_displacement_xyz_m': [float(v) for v in rows[largest][1]],
        'final_displacement_xyz_m': [float(v) for v in rows[-1][1]],
        'first_exceedance': first,
    }


def run_trial(
    roles: object,
    monitor: BenchMonitor,
    scenario: Scenario,
    scenarios: object,
    config: AdaptiveConfig,
    effort: float,
    case: dict[str, object],
    recorder: TrialRecorder,
    output: Path,
    log: Callable[[str], object],
    offline: Path | None = None,
) -> tuple[str, dict[str, object]]:
    """
    Run, assess and record one trial; return a problem ('' if none) and its row.

    Evaluator data (criterion v2 and the trajectory summary) is written to
    ``offline`` (default ``output``), apart from the confirmation side.
    """
    offline = offline or output
    gripper = scenario.gripper
    # The frozen adaptive controller with only the initial effort changed,
    # as a memory recommendation or the matched comparator would run it.
    roles.policy = roles.policy.with_config(  # type: ignore[attr-defined]
        with_initial_effort(config, gripper, effort)
    )
    criteria = retention.criteria_v2_of(scenarios, scenario)
    events: dict[str, float] = {}
    trial, evaluation, load_row, problem = bench.run_scenario(roles, scenario, criteria, events)
    specs = sensor_specs(gripper)
    deadline = time.monotonic() + SENSOR_WAIT_S
    while not monitor.covered_until(events['trial_end'], len(specs)):
        if time.monotonic() > deadline:
            break
        time.sleep(0.01)
    received = monitor.between(
        events['reference_start'] - EVENT_MARGIN_S, events['trial_end'] + EVENT_MARGIN_S
    )
    monitor.forget_before(events['trial_end'])
    observations = [observation for _, observation in received]
    assessment = assess(observations, TaskEvents(**events), specs)
    delays = [r - o.stamp for r, o in received]
    trial_id = evaluation.trial_id
    recorder.write(trial)
    row = {
        'trial_id': trial_id,
        'gripper': gripper,
        'object_name': scenario.object_name,
        'load': scenario.load.name,
        **case,
        'initial_effort': effort,
        'events': events,
        'observations': len(observations),
        'delivery_delay_s': {
            'mean': sum(delays) / len(delays) if delays else None,
            'max': max(delays, default=None),
        },
        'assessment': assessment.to_record(),
    }
    _append(output / 'sensing.jsonl', row)
    with gzip.open(output / 'observations.jsonl.gz', 'at', encoding='utf-8') as stream:
        for observation in observations:
            stream.write(json.dumps({'trial_id': trial_id, **observation.to_record()}) + '\n')
    _append(offline / 'evaluation_v2.jsonl', json.loads(evaluation.to_json()))
    _append(
        offline / 'evaluator_offline.jsonl',
        {'trial_id': trial_id, **_evaluator_summary(roles, events)},
    )
    _append(output / 'load.jsonl', {**load_row, 'release_problem': problem})
    log(
        f'{trial_id} [{case["case"]}, effort {effort:g}]: bench '
        f'{assessment.outcome.value} {list(assessment.reasons)[:2]}'
        + (f'; {problem}' if problem else '')
    )
    return (f'{trial_id}: {problem}' if problem else ''), row


def _append(path: Path, row: dict[str, object]) -> None:
    with path.open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(row, sort_keys=True) + '\n')


def development_scenarios(gripper: str) -> list[Scenario]:
    """Return the gripper's development scenarios, first placement repetition."""
    scenarios = load_scenarios(V2_FILE)
    return [
        s for s in scenarios.scenarios('development') if s.repetition == 0 and s.gripper == gripper
    ]


def subsets_of(gripper: str) -> dict[str, list[str]]:
    """Return the gripper's criterion subsets."""
    return criterion_subsets(
        gripper, sorted({s.object_name for s in development_scenarios(gripper)})
    )


def plan(
    subsets: Sequence[str], grippers: Sequence[str], objects: Sequence[str] = ()
) -> list[tuple[Scenario, dict[str, object]]]:
    """Return the trials (development split, first repetition) and their case labels."""
    trials: list[tuple[Scenario, dict[str, object]]] = []
    for gripper in grippers:
        own = development_scenarios(gripper)
        split = subsets_of(gripper)
        for subset in subsets:
            chosen = [
                s
                for s in own
                if s.object_name in split[subset] and (not objects or s.object_name in objects)
            ]
            if not chosen:
                continue
            trials.extend((s, {'subset': subset, 'case': 'grasp'}) for s in chosen)
            first = chosen[0]
            empty = replace(
                first,
                scenario_id=f'{first.scenario_id}/empty',
                offset_m=EMPTY_OFFSET_M[gripper],
            )
            trials.append((empty, {'subset': subset, 'case': 'empty_closure'}))
    return trials


def main(argv: Sequence[str] | None = None) -> int:
    """Run the chosen criterion subsets."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--subset', action='append', choices=SUBSETS, required=True)
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--object', action='append', default=[], help='restrict (smoke runs)')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    grippers = args.gripper or sorted(EFFORT_GRID)
    output: Path = args.output
    output.mkdir(parents=True, exist_ok=True)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    config = load_adaptive_config(catalog, bench.DEFAULT_ADAPTIVE_CONFIG)
    trials = plan(args.subset, grippers, args.object)
    metadata = run_metadata(
        [Path(V2_FILE), bench.DEFAULT_ADAPTIVE_CONFIG],
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={
            'harness': 'benchmarks/outcome_sensing/validate.py',
            'validation': VALIDATION,
            'subsets': ','.join(args.subset),
            'role': 'application',
        },
    )
    recorder = TrialRecorder(output / 'application.jsonl', metadata)
    groups: dict[tuple[str, str], list[tuple[Scenario, dict[str, object]]]] = {}
    for scenario, case in trials:
        groups.setdefault((scenario.gripper, scenario.object_name), []).append((scenario, case))
    problems: list[str] = []
    launches: list[dict[str, object]] = []
    rclpy.init()
    try:
        for (gripper, object_name), group in groups.items():
            pending = list(group)
            while pending:
                seed = zlib.crc32(
                    f'{SENSING_SEED}:{gripper}:{object_name}:{len(launches)}'.encode()
                )
                launches.append({'gripper': gripper, 'object': object_name, 'sensing_seed': seed})
                arguments = ['experimental_sensing:=true', f'sensing_seed:={seed}']
                with retention.simulation(
                    gripper, object_name, output / 'launch.log', 'anchored', arguments
                ):
                    roles = bench.start_roles(
                        gripper, object_name, ADAPTIVE, bench.DEFAULT_ADAPTIVE_CONFIG
                    )
                    monitor = BenchMonitor(gripper)
                    if not monitor.wait_ready(len(sensor_specs(gripper))):
                        print(f'{gripper}/{object_name}: no bench observations before the trials')
                    try:
                        while pending:
                            scenario, case = pending.pop(0)
                            effort = trial_effort(scenario.scenario_id, gripper)
                            problem, _ = run_trial(
                                roles,
                                monitor,
                                scenario,
                                scenarios,
                                config,
                                effort,
                                case,
                                recorder,
                                output,
                                print,
                            )
                            if problem:
                                problems.append(problem)
                                break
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
        'subsets': {gripper: subsets_of(gripper) for gripper in grippers},
        'objects': list(args.object),
        'subset_seed': SUBSET_SEED,
        'effort_seed': EFFORT_SEED,
        'effort_grid': EFFORT_GRID,
        'trials': len(trials),
        'launches': launches,
        'problems': problems,
        'metadata': metadata,
    }
    name = 'run_' + '_'.join(args.subset) + '.json'
    (output / name).write_text(json.dumps(summary, indent=2, default=str) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())

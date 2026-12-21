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
Offline analysis of the targeted failure validation (05C).

Reads the files of targeted_validation.py ``run``: the bench side
(``sensing.jsonl``, ``observations.jsonl.gz``) and, from ``offline/``, the
reference (``evaluation_v2.jsonl``) and the evaluator's trajectory summary.
Nothing computed here reaches the criterion; criterion v2 is the reference
only. Definitions as analyse_validation.py (C08): positive = success; a
false success (FP) is a reference failure the bench confirms as success.

Reported, all from the recorded files:

- confusion matrices: natural trials overall, per gripper, per failure
  mode (perturbation family) and per v2 class; occluder fault-injection
  runs separately; invalid reference evaluations separately;
- false-success, false-failure, unknown and correct-success rates with
  exact (Clopper-Pearson) 95 % intervals;
- latency and data gaps;
- every disagreement with the evaluator's displacement and the beams'
  readings, for a physical explanation;
- offline fault cases on every natural grasp trial (``FAULTS``): beams
  removed, outages, cuts, delayed delivery, invalid calibration and an
  occlusion starting during the load. Faults that only remove observations
  are as C08; the others change the recorded observations as the declared
  fault would (never the recorded files);
- the declared beam-path check (``path_check``) on every trial.

    python benchmarks/outcome_sensing/analyse_targeted.py \
        results/outcome_sensing/targeted_validation
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import replace
import gzip
import importlib.util
import json
import math
from pathlib import Path
import sys

from grasping_control.experimental.outcome import beam_path
from grasping_control.experimental.outcome.criterion import assess, SensorSpec, TaskEvents
from grasping_control.experimental.outcome.observation import SensorObservation, Validity
from grasping_simulation import retention_sensors
import yaml

HERE = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location(
    'outcome_sensing_analyse_validation', HERE / 'analyse_validation.py'
)
assert _SPEC is not None and _SPEC.loader is not None
c08 = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = c08
_SPEC.loader.exec_module(c08)
TASK_INPUTS = HERE.parent / 'experience_collection' / 'task_inputs_v1.yaml'

ANALYSIS = 'bench-laser-failure-validation/1/analysis'
CONFIDENCE = 0.95
# Offline fault parameters, declared with the protocol.
OUTAGE_S = 0.2  # both beams silent from the load start (as C08)
LONG_OUTAGE_S = 0.5  # one beam silent from the support removal
DELAY_S = 0.5  # extra delivery delay from the load start
DECISION_WAIT_S = 0.2  # the monitor decides this long after the trial end
OCCLUDER_READING_M = 0.059  # the plate of the occluder runs, read along the beam
WRONG_CALIBRATION = 'bench-laser-calibration/0'


# --------------------------------------------------------------- statistics


def _binomial_cdf(k: int, n: int, p: float) -> float:
    return sum(math.comb(n, i) * p**i * (1.0 - p) ** (n - i) for i in range(k + 1))


def clopper_pearson(k: int, n: int, confidence: float = CONFIDENCE) -> tuple[float, float] | None:
    """Return the exact two-sided interval of a binomial proportion (None if n is 0)."""
    if n == 0:
        return None
    alpha = 1.0 - confidence

    def solve(target: Callable[[float], float]) -> float:
        low, high = 0.0, 1.0
        for _ in range(200):
            middle = (low + high) / 2.0
            if target(middle) > 0.0:
                low = middle
            else:
                high = middle
        return (low + high) / 2.0

    lower = 0.0 if k == 0 else solve(lambda p: alpha / 2 - (1.0 - _binomial_cdf(k - 1, n, p)))
    upper = 1.0 if k == n else solve(lambda p: _binomial_cdf(k, n, p) - alpha / 2)
    return lower, upper


def rate(k: int, n: int) -> dict[str, object]:
    """Return ``k`` of ``n`` with the observed rate and its exact 95 % interval."""
    interval = clopper_pearson(k, n)
    return {
        'k': k,
        'n': n,
        'rate': k / n if n else None,
        'exact95': list(interval) if interval else None,
    }


# --------------------------------------------------------------- loading


def load(
    directory: Path,
) -> tuple[list[dict[str, object]], dict[str, list[SensorObservation]]]:
    """Return the joined trials (bench verdict, reference, trajectory) and observations."""
    offline = directory / 'offline'
    v2 = {str(r['trial_id']): r for r in c08._rows(offline / 'evaluation_v2.jsonl')}
    trajectory = {str(r['trial_id']): r for r in c08._rows(offline / 'evaluator_offline.jsonl')}
    trials = []
    for row in c08._rows(directory / 'sensing.jsonl'):
        trial_id = str(row['trial_id'])
        trials.append({**row, 'v2': v2.get(trial_id), 'evaluator': trajectory.get(trial_id)})
    observations: dict[str, list[SensorObservation]] = {}
    with gzip.open(directory / 'observations.jsonl.gz', 'rt', encoding='utf-8') as stream:
        for line in stream:
            record = json.loads(line)
            trial_id = record.pop('trial_id')
            observations.setdefault(trial_id, []).append(SensorObservation.from_record(record))
    return trials, observations


def reference_of(trial: Mapping[str, object]) -> str | None:
    """Return the reference outcome, or None for an invalid evaluation."""
    return c08.reference_of(dict(trial))  # type: ignore[no-any-return]


def outcome_of(trial: Mapping[str, object]) -> str:
    """Return the bench verdict."""
    assessment = trial['assessment']
    assert isinstance(assessment, Mapping)
    return str(assessment['outcome'])


# --------------------------------------------------------------- summaries


def summary(trials: Sequence[Mapping[str, object]]) -> dict[str, object]:
    """Return the confusion matrix and rates of reference-valid grasp trials."""
    grasp = [t for t in trials if t['case'] == 'grasp']
    valid = [t for t in grasp if reference_of(t) is not None]
    pairs = Counter((reference_of(t), outcome_of(t)) for t in valid)
    failures = sum(v for (r, _), v in pairs.items() if r == 'failure')
    successes = sum(v for (r, _), v in pairs.items() if r == 'success')
    return {
        'trials': len(trials),
        'grasp_trials': len(grasp),
        'invalid_evaluations': len(grasp) - len(valid),
        'invalid_evaluation_bench': dict(
            Counter(outcome_of(t) for t in grasp if reference_of(t) is None)
        ),
        'valid_failures': failures,
        'valid_successes': successes,
        'matrix': {
            'reference_failure': {
                o: pairs[('failure', o)] for o in ('failure', 'success', 'unknown')
            },
            'reference_success': {
                o: pairs[('success', o)] for o in ('success', 'failure', 'unknown')
            },
        },
        'false_success': rate(pairs[('failure', 'success')], failures),
        'false_failure': rate(pairs[('success', 'failure')], successes),
        'failure_detected': rate(pairs[('failure', 'failure')], failures),
        'success_correct': rate(pairs[('success', 'success')], successes),
        'unknown': rate(
            pairs[('failure', 'unknown')] + pairs[('success', 'unknown')], failures + successes
        ),
        'unknown_on_failures': rate(pairs[('failure', 'unknown')], failures),
        'unknown_on_successes': rate(pairs[('success', 'unknown')], successes),
        'v2_classes': c08.crosstab(trials),
    }


def by(
    trials: Sequence[Mapping[str, object]], key: Callable[[Mapping[str, object]], str]
) -> dict[str, object]:
    """Return ``summary`` per value of ``key``."""
    groups: dict[str, list[Mapping[str, object]]] = {}
    for trial in trials:
        groups.setdefault(key(trial), []).append(trial)
    return {name: summary(group) for name, group in sorted(groups.items())}


def gaps(trials: Iterable[Mapping[str, object]]) -> dict[str, object]:
    """Return the largest observation gap per beam over the assessed window."""
    values: dict[str, list[float]] = {}
    for trial in trials:
        assessment = trial['assessment']
        assert isinstance(assessment, Mapping)
        for beam in assessment['beams']:
            if beam.get('max_gap_s') is not None:
                name = str(beam['sensor_id']).rsplit('/', 1)[-1]
                values.setdefault(name, []).append(float(beam['max_gap_s']))
    return {name: c08._summary(v) for name, v in sorted(values.items())}


def failure_objects(trials: Iterable[Mapping[str, object]]) -> dict[str, int]:
    """Return reference-valid failures per gripper and object."""
    return dict(
        sorted(
            Counter(
                f'{t["gripper"]}/{t["object_name"]}'
                for t in trials
                if t['case'] == 'grasp' and reference_of(t) == 'failure'
            ).items()
        )
    )


# --------------------------------------------------------------- offline faults

Fault = Callable[
    [list[SensorObservation], TaskEvents, list[SensorSpec], Mapping[str, object]],
    list[SensorObservation],
]


def _beam(specs: Sequence[SensorSpec], name: str) -> str:
    return next(spec.sensor_id for spec in specs if spec.sensor_id.endswith(name))


def _delayed(
    observations: list[SensorObservation],
    events: TaskEvents,
    specs: list[SensorSpec],
    trial: Mapping[str, object],
) -> list[SensorObservation]:
    """Keep what arrives before the decision when delivery is ``DELAY_S`` later."""
    delays = trial.get('delivery_delay_s')
    usual = float(delays['max']) if isinstance(delays, Mapping) and delays.get('max') else 0.0
    decision = events.trial_end + DECISION_WAIT_S
    return [
        o
        for o in observations
        if o.stamp < events.load_start or o.stamp + usual + DELAY_S <= decision
    ]


def _recalibrated(beam: str) -> Fault:
    def fault(
        observations: list[SensorObservation],
        events: TaskEvents,
        specs: list[SensorSpec],
        trial: Mapping[str, object],
    ) -> list[SensorObservation]:
        sensor = _beam(specs, beam)
        return [
            replace(o, calibration_version=WRONG_CALIBRATION) if o.sensor_id == sensor else o
            for o in observations
        ]

    return fault


def _uncalibrated(
    observations: list[SensorObservation],
    events: TaskEvents,
    specs: list[SensorSpec],
    trial: Mapping[str, object],
) -> list[SensorObservation]:
    """Both beams report ``uncalibrated`` from the support removal (no value)."""
    return [
        replace(o, validity=Validity.UNCALIBRATED, value=math.nan, uncertainty=math.nan)
        if o.stamp >= events.support_removed
        else o
        for o in observations
    ]


def _occluded_during_load(beam: str) -> Fault:
    def fault(
        observations: list[SensorObservation],
        events: TaskEvents,
        specs: list[SensorSpec],
        trial: Mapping[str, object],
    ) -> list[SensorObservation]:
        sensor = _beam(specs, beam)
        return [
            replace(o, value=OCCLUDER_READING_M)
            if o.sensor_id == sensor
            and o.stamp >= events.load_start
            and o.validity.value == 'valid'
            else o
            for o in observations
        ]

    return fault


FAULTS: dict[str, Fault] = {
    'bottom_beam_removed': lambda obs, ev, specs, t: [
        o for o in obs if o.sensor_id != _beam(specs, 'laser_bottom')
    ],
    'side_beam_removed': lambda obs, ev, specs, t: [
        o for o in obs if o.sensor_id != _beam(specs, 'laser_side')
    ],
    'outage_at_load_start': lambda obs, ev, specs, t: [
        o for o in obs if not ev.load_start <= o.stamp < ev.load_start + OUTAGE_S
    ],
    'side_outage_at_support_removal': lambda obs, ev, specs, t: [
        o
        for o in obs
        if not (
            o.sensor_id == _beam(specs, 'laser_side')
            and ev.support_removed <= o.stamp < ev.support_removed + LONG_OUTAGE_S
        )
    ],
    'cut_at_load_end': lambda obs, ev, specs, t: [o for o in obs if o.stamp <= ev.load_end],
    'cut_at_support_removal': lambda obs, ev, specs, t: [
        o for o in obs if o.stamp < ev.support_removed
    ],
    'delayed_delivery': _delayed,
    'wrong_calibration_side': _recalibrated('laser_side'),
    'uncalibrated_after_support_removal': _uncalibrated,
    'bottom_occluded_during_load': _occluded_during_load('laser_bottom'),
    'side_occluded_during_load': _occluded_during_load('laser_side'),
}
# A fault that only loses or invalidates data must never create a success.
ABSTAIN_FAULTS = tuple(name for name in FAULTS if 'occluded' not in name)


def faults(
    trials: Iterable[Mapping[str, object]], observations: Mapping[str, list[SensorObservation]]
) -> dict[str, object]:
    """Re-assess every natural grasp trial under each offline fault."""
    results: dict[str, object] = {}
    chosen = [t for t in trials if t['case'] == 'grasp' and t.get('mode') == 'natural']
    for name, fault in FAULTS.items():
        transitions: Counter[str] = Counter()
        became_success: list[str] = []
        false_success: list[str] = []
        for trial in chosen:
            events = TaskEvents(**trial['events'])  # type: ignore[arg-type]
            specs = c08._specs(dict(trial))
            recorded = list(observations.get(str(trial['trial_id']), []))
            outcome = assess(fault(recorded, events, specs, trial), events, specs).outcome.value
            original = outcome_of(trial)
            transitions[f'{original}->{outcome}'] += 1
            if outcome == 'success' and original != 'success':
                became_success.append(str(trial['trial_id']))
            if outcome == 'success' and reference_of(trial) == 'failure':
                false_success.append(str(trial['trial_id']))
        results[name] = {
            'transitions': dict(sorted(transitions.items())),
            'became_success': became_success,
            'false_success': false_success,
        }
    return results


# --------------------------------------------------------------- beam path


def bench_geometry(gripper: str) -> dict[str, beam_path.BeamGeometry]:
    """Return the calibrated beam geometry of ``gripper``'s bench."""
    geometry = {}
    for beam in retention_sensors.BEAMS[gripper]:
        horizontal = math.hypot(beam.position[0], beam.position[1])
        geometry[beam.name] = beam_path.BeamGeometry(beam.name, horizontal, beam.position[2])
    return geometry


def declared_objects(path: Path = TASK_INPUTS) -> dict[str, beam_path.DeclaredObject]:
    """Return the declared objects of the collection task inputs."""
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    return {
        name: beam_path.declared_object(inputs) for name, inputs in document['objects'].items()
    }


def trial_path_check(
    trial: Mapping[str, object], objects: Mapping[str, beam_path.DeclaredObject]
) -> beam_path.PathCheck:
    """Return the beam-path check of one recorded trial."""
    gripper = str(trial['gripper'])
    assessment = trial['assessment']
    assert isinstance(assessment, Mapping)
    references: dict[str, float | None] = {
        str(beam['sensor_id']).rsplit('/', 1)[-1]: beam.get('reference_m')
        for beam in assessment['beams']
    }
    return beam_path.check(
        references,
        bench_geometry(gripper),
        retention_sensors.GRASP_HEIGHTS[gripper],
        objects[str(trial['object_name'])],
    )


def path_checks(trials: Iterable[Mapping[str, object]]) -> dict[str, object]:
    """Return the beam-path check per trial group and what it would refuse."""
    objects = declared_objects()
    groups: dict[str, Counter[str]] = {}
    refused_successes: list[str] = []
    residuals: dict[str, list[float]] = {}
    for trial in trials:
        if trial['case'] != 'grasp':
            continue
        result = trial_path_check(trial, objects)
        group = f'{trial.get("mode")}/{trial.get("occluder") or "-"}'
        groups.setdefault(group, Counter())[
            f'{"passed" if result.passed else "failed"}/{outcome_of(trial)}'
        ] += 1
        if not result.passed and outcome_of(trial) == 'success':
            refused_successes.append(str(trial['trial_id']))
        if trial.get('mode') == 'natural':
            for name, value in result.residuals_m.items():
                residuals.setdefault(name, []).append(abs(value))
    return {
        'check': beam_path.BEAM_PATH_CHECK,
        'tolerance_m': beam_path.TOLERANCE_M,
        'by_group': {name: dict(sorted(c.items())) for name, c in sorted(groups.items())},
        'refused_successes': refused_successes,
        'natural_abs_residual_m': {name: c08._summary(v) for name, v in residuals.items()},
    }


# --------------------------------------------------------------- disagreements

DISAGREEMENT = c08.disagreements


def analyse(directory: Path) -> dict[str, object]:
    """Return the analysis of the targeted validation in ``directory``."""
    trials, observations = load(directory)
    natural = [t for t in trials if t.get('mode') == 'natural']
    occluded = [t for t in trials if t.get('mode') == 'fault_occluder']
    grasp = [t for t in natural if t['case'] == 'grasp']
    return {
        'analysis': ANALYSIS,
        'trials': len(trials),
        'natural': summary(natural),
        'natural_by_gripper': by(natural, lambda t: str(t['gripper'])),
        'natural_by_mode': by(grasp, lambda t: str(t['family'])),
        'natural_by_gripper_and_mode': by(grasp, lambda t: f'{t["gripper"]}/{t["family"]}'),
        'natural_by_v2_class': by(
            grasp,
            lambda t: str(t['v2']['classification']) if isinstance(t['v2'], Mapping) else '-',
        ),
        'valid_failures_per_object': failure_objects(natural),
        'empty_closures': [
            {
                'trial_id': t['trial_id'],
                'bench': outcome_of(t),
                'v2': t['v2']['classification'] if isinstance(t['v2'], Mapping) else None,
                'reasons': t['assessment']['reasons'],  # type: ignore[index]
            }
            for t in natural
            if t['case'] == 'empty_closure'
        ],
        'occluder_runs': {
            'summary': summary(occluded),
            'by_beam': by(occluded, lambda t: str(t['occluder'])),
            'trials': [
                {
                    'trial_id': t['trial_id'],
                    'occluder': t['occluder'],
                    'family': t['family'],
                    'bench': outcome_of(t),
                    'reference': reference_of(t),
                    'v2': t['v2']['classification'] if isinstance(t['v2'], Mapping) else None,
                }
                for t in occluded
            ],
        },
        'latency': c08.latency(natural),
        'gaps_s': gaps(natural),
        'disagreements': DISAGREEMENT(natural),
        'occluder_disagreements': DISAGREEMENT(occluded),
        'offline_faults': faults(trials, observations),
        'path_check': path_checks(trials),
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Write analysis.json next to the data and print its headline."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    args = parser.parse_args(argv)
    result = analyse(args.directory)
    path = args.directory / 'analysis.json'
    path.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    natural = result['natural']
    assert isinstance(natural, dict)
    for key in ('valid_failures', 'valid_successes', 'invalid_evaluations', 'matrix'):
        print(f'{key}: {natural[key]}')
    for key in ('false_success', 'false_failure', 'success_correct', 'unknown'):
        print(f'{key}: {natural[key]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

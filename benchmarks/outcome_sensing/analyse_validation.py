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
Offline analysis of the bench laser confirmation validation (05B C08).

Reads the files written by validate.py and compares the independent
criterion's verdicts with criterion v2 **offline**: v2 is the reference
here only, and nothing computed here flows back into the criterion.

Reference outcome from criterion v2: ``retained`` is a success;
``lost_during_grasp``, ``lost_during_support_removal``, ``lost_during_load``
and ``excessive_displacement`` are failures; ``invalid_placement`` and
``invalid_evaluation`` have no reference (reported separately). With
"positive" meaning a confirmed success: TP = bench success and v2 success,
FP = bench success but v2 failure (the costly error: a failure confirmed
as success), TN = both failure, FN = bench failure but v2 success.
Unknowns are counted separately, never folded into either side.

Invalid-observation cases: for every recorded grasp trial, the recording is
re-assessed after **removing** observations (never adding or changing
any): one beam removed; a 0.2 s outage of both beams from the load start;
the stream cut at the load end.

    python benchmarks/outcome_sensing/analyse_validation.py \
        results/outcome_sensing/validation --subset criterion_development
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Callable, Iterable, Mapping, Sequence
import gzip
import json
from pathlib import Path
import statistics
import sys

from grasping_control.experimental.outcome.criterion import (
    assess,
    SensorSpec,
    TaskEvents,
)
from grasping_control.experimental.outcome.observation import SensorObservation

REFERENCE = {
    'retained': 'success',
    'lost_during_grasp': 'failure',
    'lost_during_support_removal': 'failure',
    'lost_during_load': 'failure',
    'excessive_displacement': 'failure',
}
OUTAGE_S = 0.2


def _rows(path: Path) -> list[dict[str, object]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]


def load(directory: Path) -> tuple[list[dict[str, object]], dict[str, list[SensorObservation]]]:
    """Return the joined trial rows and the observations per trial."""
    v2 = {str(r['trial_id']): r for r in _rows(directory / 'evaluation_v2.jsonl')}
    offline = {str(r['trial_id']): r for r in _rows(directory / 'evaluator_offline.jsonl')}
    trials = []
    for row in _rows(directory / 'sensing.jsonl'):
        trial_id = str(row['trial_id'])
        trials.append({**row, 'v2': v2.get(trial_id), 'evaluator': offline.get(trial_id)})
    observations: dict[str, list[SensorObservation]] = {}
    path = directory / 'observations.jsonl.gz'
    if path.exists():
        with gzip.open(path, 'rt', encoding='utf-8') as stream:
            for line in stream:
                record = json.loads(line)
                trial_id = record.pop('trial_id')
                observations.setdefault(trial_id, []).append(SensorObservation.from_record(record))
    return trials, observations


def reference_of(trial: dict[str, object]) -> str | None:
    """Return the v2 reference outcome (None without one)."""
    v2 = trial.get('v2')
    if not isinstance(v2, dict):
        return None
    return REFERENCE.get(str(v2['classification']))


def confusion(trials: Iterable[dict[str, object]]) -> dict[str, object]:
    """Return TP/TN/FP/FN, unknowns and unreferenced counts."""
    counts: Counter[str] = Counter()
    for trial in trials:
        outcome = str(trial['assessment']['outcome'])  # type: ignore[index]
        reference = reference_of(trial)
        if reference is None:
            counts[f'no_reference_{outcome}'] += 1
        elif outcome == 'unknown':
            counts[f'unknown_ref_{reference}'] += 1
        elif outcome == 'success':
            counts['TP' if reference == 'success' else 'FP'] += 1
        else:
            counts['TN' if reference == 'failure' else 'FN'] += 1
    decided = counts['TP'] + counts['TN'] + counts['FP'] + counts['FN']
    referenced = decided + counts['unknown_ref_success'] + counts['unknown_ref_failure']
    result: dict[str, object] = dict(sorted(counts.items()))
    result['referenced'] = referenced
    result['decided'] = decided
    result['agreement_of_decided'] = (counts['TP'] + counts['TN']) / decided if decided else None
    result['unknown_rate'] = (referenced - decided) / referenced if referenced else None
    confirmed = counts['TP'] + counts['FP']
    result['false_success_share'] = counts['FP'] / confirmed if confirmed else None
    return result


def crosstab(trials: Iterable[dict[str, object]]) -> dict[str, dict[str, int]]:
    """Return bench outcome counts per v2 classification."""
    table: dict[str, Counter[str]] = {}
    for trial in trials:
        v2 = trial.get('v2')
        name = str(v2['classification']) if isinstance(v2, dict) else 'missing'
        table.setdefault(name, Counter())[str(trial['assessment']['outcome'])] += 1  # type: ignore[index]
    return {name: dict(sorted(counts.items())) for name, counts in sorted(table.items())}


def latency(trials: Iterable[dict[str, object]]) -> dict[str, object]:
    """Return decision and delivery latencies (s)."""
    detection, after_removal, delivery = [], [], []
    for trial in trials:
        assessment = trial['assessment']
        events = trial['events']
        assert isinstance(assessment, dict) and isinstance(events, dict)
        delays = trial.get('delivery_delay_s')
        if isinstance(delays, dict) and delays.get('max') is not None:
            delivery.append(float(delays['max']))
        if assessment['outcome'] != 'failure' or assessment['decided_at'] is None:
            continue
        after_removal.append(float(assessment['decided_at']) - float(events['support_removed']))
        evaluator = trial.get('evaluator')
        if isinstance(evaluator, dict) and evaluator.get('first_exceedance') is not None:
            detection.append(
                float(assessment['decided_at']) - float(evaluator['first_exceedance'])
            )
    return {
        'failure_onset_vs_evaluator_s': _summary(detection),
        'failure_decision_after_support_removal_s': _summary(after_removal),
        'max_delivery_delay_per_trial_s': _summary(delivery),
        'success_available': 'at trial end plus the delivery delay',
    }


def _summary(values: Sequence[float]) -> dict[str, object]:
    if not values:
        return {'n': 0}
    ordered = sorted(values)
    return {
        'n': len(ordered),
        'min': ordered[0],
        'median': statistics.median(ordered),
        'max': ordered[-1],
    }


def disagreements(trials: Iterable[dict[str, object]]) -> list[dict[str, object]]:
    """Return every trial whose bench verdict differs from the v2 reference."""
    rows = []
    for trial in trials:
        assessment = trial['assessment']
        assert isinstance(assessment, dict)
        reference = reference_of(trial)
        outcome = assessment['outcome']
        if reference is None or outcome == reference:
            continue
        v2 = trial['v2']
        evaluator = trial.get('evaluator') or {}
        assert isinstance(v2, dict) and isinstance(evaluator, dict)
        measurements = v2.get('measurements', {})
        assert isinstance(measurements, dict)
        rows.append(
            {
                'trial_id': trial['trial_id'],
                'case': trial['case'],
                'initial_effort': trial['initial_effort'],
                'bench': outcome,
                'bench_reasons': assessment['reasons'],
                'v2': v2['classification'],
                'v2_reason': v2.get('reason'),
                'v2_grasp_displacement_m': measurements.get('grasp_displacement_m'),
                'v2_load_displacement_m': measurements.get('load_displacement_m'),
                'evaluator_max_xyz_m': evaluator.get('max_displacement_xyz_m'),
                'beams': {
                    str(beam['sensor_id']).rsplit('/', 1)[-1]: {
                        'verdict': beam['verdict'],
                        'max_abs_displacement_m': beam['max_abs_displacement_m'],
                        'left_path_samples': beam['left_path_samples'],
                    }
                    for beam in assessment['beams']
                },
            }
        )
    return rows


def _specs(trial: dict[str, object]) -> list[SensorSpec]:
    assessment = trial['assessment']
    assert isinstance(assessment, dict)
    gripper = str(trial['gripper'])
    names = [str(b['sensor_id']) for b in assessment['beams']] or [
        f'bench/{gripper}/laser_bottom',
        f'bench/{gripper}/laser_side',
    ]
    return [SensorSpec(name, 'bench-laser-calibration/1', 0.05, 0.15) for name in names]


Removal = Callable[
    [list[SensorObservation], TaskEvents, list[SensorSpec]], list[SensorObservation]
]

REMOVALS: dict[str, Removal] = {
    'one_beam_removed': lambda obs, ev, specs: [
        o for o in obs if o.sensor_id != specs[-1].sensor_id
    ],
    'outage_at_load_start': lambda obs, ev, specs: [
        o for o in obs if not ev.load_start <= o.stamp < ev.load_start + OUTAGE_S
    ],
    'cut_at_load_end': lambda obs, ev, specs: [o for o in obs if o.stamp <= ev.load_end],
}


def invalid_cases(
    trials: Iterable[dict[str, object]], observations: dict[str, list[SensorObservation]]
) -> dict[str, dict[str, object]]:
    """Re-assess every grasp trial with observations removed."""
    results: dict[str, dict[str, object]] = {}
    for name, removal in REMOVALS.items():
        outcomes: Counter[str] = Counter()
        changed_to_success = []
        for trial in trials:
            if trial['case'] != 'grasp':
                continue
            recorded = observations.get(str(trial['trial_id']), [])
            events = TaskEvents(**trial['events'])  # type: ignore[arg-type]
            specs = _specs(trial)
            original = str(trial['assessment']['outcome'])  # type: ignore[index]
            outcome = assess(removal(recorded, events, specs), events, specs).outcome.value
            outcomes[f'{original}->{outcome}'] += 1
            if outcome == 'success' and original != 'success':
                changed_to_success.append(trial['trial_id'])
        results[name] = {
            'transitions': dict(sorted(outcomes.items())),
            'became_success': changed_to_success,
        }
    return results


def _assessment(trial: Mapping[str, object]) -> Mapping[str, object]:
    assessment = trial['assessment']
    assert isinstance(assessment, Mapping)
    return assessment


def analyse(directory: Path, subset: str) -> dict[str, object]:
    """Return the analysis of one criterion subset."""
    trials, observations = load(directory)
    chosen = [t for t in trials if t['subset'] == subset]
    by_gripper: dict[str, object] = {}
    for gripper in sorted({str(t['gripper']) for t in chosen}):
        own = [t for t in chosen if t['gripper'] == gripper]
        grasps = [t for t in own if t['case'] == 'grasp']
        by_gripper[gripper] = {
            'trials': len(own),
            'grasp_confusion': confusion(grasps),
            'crosstab': crosstab(own),
            'empty_closures': [
                {
                    'trial_id': t['trial_id'],
                    'outcome': _assessment(t)['outcome'],
                    'reasons': _assessment(t)['reasons'],
                }
                for t in own
                if t['case'] == 'empty_closure'
            ],
            'unknown_reasons': dict(
                Counter(
                    reason.split(':', 1)[0]
                    for t in grasps
                    if t['assessment']['outcome'] == 'unknown'  # type: ignore[index]
                    for reason in t['assessment']['reasons']  # type: ignore[index]
                )
            ),
        }
    grasps = [t for t in chosen if t['case'] == 'grasp']
    return {
        'subset': subset,
        'trials': len(chosen),
        'grasp_confusion': confusion(grasps),
        'by_gripper': by_gripper,
        'latency': latency(chosen),
        'disagreements': disagreements(chosen),
        'invalid_observation_cases': invalid_cases(chosen, observations),
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Analyse one subset and write analysis_<subset>.json next to the data."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--subset', required=True)
    args = parser.parse_args(argv)
    result = analyse(args.directory, args.subset)
    path = args.directory / f'analysis_{args.subset}.json'
    path.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k != 'disagreements'}, indent=1))
    print(f'{len(result["disagreements"])} disagreements')  # type: ignore[arg-type]
    return 0


if __name__ == '__main__':
    sys.exit(main())

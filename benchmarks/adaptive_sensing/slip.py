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
Slip and object-loss indicators during the load test (offline).

Ground truth comes from the evaluator (object pose and gripper-object
contact force), offline only. Over the load test (``load`` and ``margin``
phases, the external load applied) the object displacement is measured
from its position at the load start. The gripper base is fixed, so this
is displacement relative to the base: it includes finger yielding (the
fingers moving with the object), not only sliding on the pads; pad poses
were not recorded, so the two are not separated.

Each development trial falls into one group:

- ``loss``: the gripper-object contact force falls to zero during the load
  test and stays zero to the end of the post-load phase (sustained loss);
- ``slip``: displacement reaches ``SLIP_M`` while the object stays in
  contact;
- ``stable``: displacement stays below ``STABLE_M``;
- ``ambiguous``: between the two, reported and not scored.

Indicators, each maximised over the load test:

- ``position_change`` (stock): finger joint position change since the load
  start (the Franka finger joint, m; the Robotiq driver joint, rad);
- ``velocity_peak`` (estimated): peak finite-difference velocity magnitude;
- ``effort_change`` (Robotiq only, partial stock equivalent ``gCU``):
  actuator torque change since the load start, N m;
- ``touch_drop`` (instrumented): fractional drop of the summed pad touch
  force from its load-start value;
- ``closed_stop`` (stock, object-lost status): the fingers reach the closed
  stop (the ``at_closed_stop`` gate of contact.py);
- ``touch_lost`` (instrumented): both pads below 0.05 N.

Slip scoring compares ``slip`` against ``stable`` trials: for each
continuous indicator the area under the ROC curve and the threshold with
the best balanced accuracy on these same trials (optimistic: tuned and
scored on one set; no held-out data), with the time from the displacement
reaching ``SLIP_M`` to the first detection at that threshold (negative: the
indicator rose first, while the object was still moving towards it). Loss
scoring compares ``loss``
against every other scored trial, with the latency from the loss onset to
the first detection.

    python benchmarks/adaptive_sensing/slip.py --cache CACHE --output results/adaptive_sensing
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
from pathlib import Path
from typing import Any

from contact import CLOSED_STOP, EXCLUDED
from grasping_control.experimental import detection
import numpy as np
from numpy.typing import NDArray
import record
import series as recording

SLIP_M = 0.001
STABLE_M = 0.0005
CONTACT_EPS_N = 1e-6
TOUCH_LOST_N = 0.05
LOAD_PHASES = ('load', 'margin')
CONTINUOUS = ('position_change', 'velocity_peak', 'effort_change', 'touch_drop')
BINARY = ('closed_stop', 'touch_lost')

Array = NDArray[Any]


def _span(trial: recording.Series, first: str, last: str) -> Array:
    t = trial.array('t')
    return np.flatnonzero((t > trial.phases[first][0]) & (t <= trial.phases[last][1]))


def truth(trial: recording.Series) -> dict[str, Any]:
    """Return the trial's group, onset stamp and peak displacement (evaluator data)."""
    t = trial.array('t')
    load = _span(trial, *LOAD_PHASES)
    through_post = _span(trial, LOAD_PHASES[0], 'post')
    obj = np.stack([trial.array(f'object_{a}') for a in 'xyz'], axis=1)
    start = load[0] - 1
    displacement = np.linalg.norm(obj[load] - obj[start], axis=1)
    contact = trial.array('contact_force')[through_post] > CONTACT_EPS_N
    loss_onset = None
    if not contact[-1]:
        last_contact = np.flatnonzero(contact)
        first_zero = 0 if last_contact.size == 0 else int(last_contact[-1]) + 1
        if through_post[first_zero] <= load[-1]:
            loss_onset = float(t[through_post[first_zero]])
    peak = float(displacement.max())
    if loss_onset is not None:
        return {'group': 'loss', 'onset': loss_onset, 'peak_displacement_m': peak}
    in_contact = trial.array('contact_force')[load] > CONTACT_EPS_N
    slipped = np.flatnonzero((displacement >= SLIP_M) & in_contact)
    if slipped.size:
        onset = float(t[load[slipped[0]]])
        return {'group': 'slip', 'onset': onset, 'peak_displacement_m': peak}
    group = 'stable' if peak < STABLE_M else 'ambiguous'
    return {'group': group, 'onset': None, 'peak_displacement_m': peak}


def indicators(trial: recording.Series) -> dict[str, dict[str, Any]]:
    """Return each indicator's peak value over the load test and its sample stamps."""
    t = trial.array('t')
    load = _span(trial, *LOAD_PHASES)
    start = load[0] - 1
    position = trial.array('position')
    stamps = t[load]
    series: dict[str, Array] = {}
    series['position_change'] = np.abs(position[load] - position[start])
    velocity = np.abs(np.diff(position[start : load[-1] + 1]) / np.diff(t[start : load[-1] + 1]))
    series['velocity_peak'] = velocity
    if trial.gripper == 'robotiq_2f85':
        effort = trial.array('actuator_effort')
        series['effort_change'] = np.abs(effort[load] - effort[start])
    touch = trial.array('touch_left') + trial.array('touch_right')
    series['touch_drop'] = np.clip(1.0 - touch[load] / max(touch[start], 1e-9), 0.0, 1.0)
    closed, tolerance = CLOSED_STOP[trial.gripper]
    series['closed_stop'] = np.array(
        [
            detection.at_closed_stop(float(p), closed, trial.closing_sign, tolerance)
            for p in position[load]
        ],
        dtype=float,
    )
    lost = (trial.array('touch_left') < TOUCH_LOST_N) & (trial.array('touch_right') < TOUCH_LOST_N)
    series['touch_lost'] = lost[load].astype(float)
    return {
        name: {'values': values, 'stamps': stamps, 'peak': float(values.max())}
        for name, values in series.items()
    }


def _first(indicator: dict[str, Any], threshold: float) -> float | None:
    above = np.flatnonzero(indicator['values'] >= threshold)
    return None if above.size == 0 else float(indicator['stamps'][above[0]])


def _auc(positive: Sequence[float], negative: Sequence[float]) -> float:
    pairs = [(p > n) + 0.5 * (p == n) for p in positive for n in negative]
    return float(np.mean(pairs))


def _best_threshold(positive: Sequence[float], negative: Sequence[float]) -> dict[str, Any]:
    best: dict[str, Any] = {}
    for threshold in sorted(set(positive) | set(negative)):
        tp = sum(v >= threshold for v in positive)
        fp = sum(v >= threshold for v in negative)
        balanced = 0.5 * (tp / len(positive) + 1.0 - fp / len(negative))
        if not best or balanced > best['balanced_accuracy']:
            best = {
                'threshold': threshold,
                'balanced_accuracy': balanced,
                'true_positives': tp,
                'false_negatives': len(positive) - tp,
                'false_positives': fp,
                'true_negatives': len(negative) - fp,
            }
    return best


def _quantiles(values: Sequence[float]) -> dict[str, float]:
    if not values:
        return {}
    q = np.percentile(values, [0, 50, 95, 100])
    return dict(zip(('min', 'median', 'p95', 'max'), (float(v) for v in q), strict=True))


def _latencies(rows: Sequence[dict[str, Any]], name: str, threshold: float) -> dict[str, Any]:
    latency = []
    for row in rows:
        first = _first(row['indicators'][name], threshold)
        if first is not None:
            latency.append(first - row['truth']['onset'])
    return _quantiles(latency)


def evaluate(trials: Sequence[recording.Series]) -> dict[str, Any]:
    """Score every indicator for slip and loss, per gripper."""
    result: dict[str, Any] = {
        'definitions': {
            'slip_m': SLIP_M,
            'stable_m': STABLE_M,
            'touch_lost_n': TOUCH_LOST_N,
            'phases': list(LOAD_PHASES),
            'displacement_reference': 'gripper base (fixed); includes finger yielding',
        },
        'grippers': {},
    }
    for gripper in ('franka_hand', 'robotiq_2f85'):
        rows: list[dict[str, Any]] = []
        for trial in trials:
            if trial.gripper != gripper or trial.kind != 'scenario':
                continue
            if trial.classification in EXCLUDED:
                continue
            rows.append(
                {
                    'trial_id': trial.trial_id,
                    'classification': trial.classification,
                    'truth': truth(trial),
                    'indicators': indicators(trial),
                }
            )
        groups: dict[str, list[dict[str, Any]]] = {}
        for row in rows:
            groups.setdefault(row['truth']['group'], []).append(row)
        stable, slip, loss = (groups.get(g, []) for g in ('stable', 'slip', 'loss'))
        not_loss = [r for r in rows if r['truth']['group'] != 'loss']
        report: dict[str, Any] = {
            'groups': {g: len(v) for g, v in sorted(groups.items())},
            'criterion_v2_by_group': {
                g: dict(
                    sorted(
                        {
                            c: sum(r['classification'] == c for r in v)
                            for c in {r['classification'] for r in v}
                        }.items()
                    )
                )
                for g, v in sorted(groups.items())
            },
            'slip_trials': [
                {
                    'trial_id': r['trial_id'],
                    'peak_displacement_m': r['truth']['peak_displacement_m'],
                    'classification': r['classification'],
                }
                for r in slip
            ],
            'slip': {},
            'loss': {},
        }
        names = [n for n in CONTINUOUS if n in rows[0]['indicators']]
        for name in names:
            positive = [r['indicators'][name]['peak'] for r in slip]
            negative = [r['indicators'][name]['peak'] for r in stable]
            entry: dict[str, Any] = {
                'by_group': {
                    g: _quantiles([r['indicators'][name]['peak'] for r in v])
                    for g, v in sorted(groups.items())
                }
            }
            if positive and negative:
                best = _best_threshold(positive, negative)
                entry['auc'] = _auc(positive, negative)
                entry['best_threshold'] = best
                entry['latency_s'] = _latencies(slip, name, best['threshold'])
            report['slip'][name] = entry
        for name in [*BINARY, *names]:
            threshold = 0.5 if name in BINARY else None
            if threshold is None:
                if not loss or not not_loss:
                    continue
                positive = [r['indicators'][name]['peak'] for r in loss]
                negative = [r['indicators'][name]['peak'] for r in not_loss]
                threshold = _best_threshold(positive, negative)['threshold']
            detected = [r for r in loss if _first(r['indicators'][name], threshold) is not None]
            false = [
                r['trial_id']
                for r in not_loss
                if _first(r['indicators'][name], threshold) is not None
            ]
            report['loss'][name] = {
                'threshold': threshold,
                'detected': len(detected),
                'loss_trials': len(loss),
                'false_positives': len(false),
                'other_trials': len(not_loss),
                'false_positive_trials': false,
                'latency_s': _latencies(loss, name, threshold),
            }
        result['grippers'][gripper] = report
    return result


def main(argv: Sequence[str] | None = None) -> int:
    """Evaluate the slip and loss indicators; write slip_detection.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=record.DEFAULT_CACHE)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    result = evaluate(record.load_or_record(args.cache))
    for gripper, report in result['grippers'].items():
        print(gripper, report['groups'], report['criterion_v2_by_group'])
        for name, entry in report['slip'].items():
            best = entry.get('best_threshold', {})
            medians = {g: round(q.get('median', 0), 4) for g, q in entry['by_group'].items()}
            print(
                f'  slip {name:16} auc {entry.get("auc", float("nan")):.2f} '
                f'best {best.get("threshold", float("nan")):.4g}: '
                f'tp {best.get("true_positives")} fn {best.get("false_negatives")} '
                f'fp {best.get("false_positives")} tn {best.get("true_negatives")} '
                f'medians {medians}'
            )
        for name, entry in report['loss'].items():
            latency = entry['latency_s']
            nan = float('nan')
            print(
                f'  loss {name:16} thr {entry["threshold"]:.4g} detected '
                f'{entry["detected"]}/{entry["loss_trials"]} fp {entry["false_positives"]}/'
                f'{entry["other_trials"]} latency median '
                f'{latency.get("median", nan):.3f} max {latency.get("max", nan):.3f} s'
            )
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'slip_detection.json'
    path.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

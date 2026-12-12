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
Candidate application-visible retention evidence against criterion v2 (offline).

Each candidate is a rule an application could evaluate on its own signals
at a decision point; its verdict ("retained" or not) is compared with the
evaluator's criterion v2 classification of the same development trial.
Criterion v2 is the reference and is not changed; no candidate feeds the
production outcome classifier.

Decision points:

- ``after_load``: the last sample of the post-load phase (what the
  application sees once the external load test is over);
- ``before_load``: the last sample of the observation window, before the
  support is removed and the load applied (would the evidence predict the
  load result?).

Empty-gripper closures (``empty`` and ``closed_stop``; no load phase) are
scored at their last sample for both points and are negatives. Trials
classified ``invalid_evaluation`` or ``invalid_placement`` are not scored.

Candidates:

- ``short_of_stop`` (stock position): the fingers rest short of the closed
  stop (contact.py's ``CLOSED_STOP`` tolerances);
- ``object_status_contact`` (stock-equivalent, Robotiq ``gOBJ`` 2 as
  estimated by detection.object_status from motion): stopped (no motion
  beyond the gateway stall velocity over the last 50 ms) short of the
  target by more than the gateway goal tolerance while closing;
- ``franka_grasp_window`` (Franka stock grasp-action result, emulated):
  the aperture within 5 mm (libfranka's default epsilons, to verify) of the
  object's width across the fingers, which the application must state; it
  is taken from the object library (the application is assumed to know it);
- ``short_of_stop_and_still`` (stock): ``short_of_stop`` and no finger
  motion beyond ``STILL`` during the load test (after_load only);
- ``touch_both`` (instrumented): both pads above 0.5 N;
- ``short_of_stop_and_touch`` (stock and instrumented).

For each decision point the results also count, per class, the samples the
application would read as ``out_of_range`` (beyond the joint range by more
than the adapters' stop tolerance): there a verdict rests on a
non-physical simulated position (a Franka finger past its soft closed
limit after a loss), not on evidence available on hardware.

    python benchmarks/adaptive_sensing/retention.py --cache CACHE --output results/adaptive_sensing
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import json
from pathlib import Path
from typing import Any

from contact import CLOSED_STOP, EXCLUDED, GOAL_TOLERANCE, STALL_VELOCITY
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.experimental import detection
from grasping_simulation.object_library import load_library
import numpy as np
import record
import series as recording

STILL = {'franka_hand': 0.001, 'robotiq_2f85': 0.02}  # m per finger; rad (driver)
STALL_WINDOW_S = 0.05
TOUCH_N = 0.5
GRASP_EPSILON_M = 0.005
NEGATIVE_KINDS = ('empty', 'closed_stop')
POINTS = ('after_load', 'before_load')
# The joint range and the adapters' stop tolerance: beyond it an observation
# reads out_of_range (adapters/common.py), not a physical measurement.
JOINT_RANGE = {
    'franka_hand': (0.0, 0.04, FrankaHandAdapter.POSITION_STOP_TOLERANCE),
    'robotiq_2f85': (0.0, 0.8, RobotiqAdapter.POSITION_STOP_TOLERANCE),
}

Rule = Callable[[recording.Series, int, float | None], bool | None]


def decision_index(trial: recording.Series, point: str) -> int:
    """Return the sample index of the decision point."""
    if trial.kind != 'scenario':
        return len(trial.columns['t']) - 1
    t = trial.array('t')
    phase = 'post' if point == 'after_load' else 'window'
    return int(np.flatnonzero(t <= trial.phases[phase][1] + 1e-9)[-1])


def out_of_range(trial: recording.Series, i: int) -> bool:
    """Return whether the application would read the decision sample as out of range."""
    low, high, tolerance = JOINT_RANGE[trial.gripper]
    columns = ('position', 'position2') if trial.gripper == 'franka_hand' else ('position',)
    return any(
        not low - tolerance <= float(trial.columns[c][i]) <= high + tolerance for c in columns
    )


def _short_of_stop(trial: recording.Series, i: int) -> bool:
    closed, tolerance = CLOSED_STOP[trial.gripper]
    position = float(trial.columns['position'][i])
    return not detection.at_closed_stop(position, closed, trial.closing_sign, tolerance)


def _object_status(trial: recording.Series, i: int) -> bool:
    t = trial.array('t')
    position = trial.array('position')
    command = detection.Command(
        trial.command['t0'],
        trial.command['start'],
        trial.command['target'],
        trial.command['speed'],
        trial.closing_sign,
    )
    recent = np.flatnonzero((t >= t[i] - STALL_WINDOW_S) & (t <= t[i]))
    motion = float(np.ptp(position[recent]))
    stopped = motion <= STALL_VELOCITY[trial.gripper] * STALL_WINDOW_S
    status = detection.object_status(
        command, float(position[i]), stopped, GOAL_TOLERANCE[trial.gripper]
    )
    return status is detection.ObjectStatus.CONTACT_CLOSING


def _still_under_load(trial: recording.Series) -> bool:
    if trial.kind != 'scenario':
        return True
    t = trial.array('t')
    position = trial.array('position')
    load = np.flatnonzero((t > trial.phases['load'][0]) & (t <= trial.phases['margin'][1]))
    start = load[0] - 1
    return float(np.abs(position[load] - position[start]).max()) <= STILL[trial.gripper]


def _touch(trial: recording.Series, i: int) -> bool:
    return bool(
        trial.columns['touch_left'][i] > TOUCH_N and trial.columns['touch_right'][i] > TOUCH_N
    )


def rules(point: str) -> dict[str, Rule]:
    """Return the candidate rules for ``point``; a rule returns None where not applicable."""

    def grasp_window(trial: recording.Series, i: int, width: float | None) -> bool | None:
        if trial.gripper != 'franka_hand':
            return None
        expected = 0.0 if width is None else width  # empty: the application expects an object
        if trial.kind == 'scenario' and width is None:
            return None
        aperture = float(trial.columns['position'][i] + trial.columns['position2'][i])
        return detection.franka_grasp_window(
            aperture, expected, GRASP_EPSILON_M, GRASP_EPSILON_M
        ) and (trial.kind == 'scenario' or expected > 0.0)

    result: dict[str, Rule] = {
        'short_of_stop': lambda trial, i, w: _short_of_stop(trial, i),
        'object_status_contact': lambda trial, i, w: _object_status(trial, i),
        'franka_grasp_window': grasp_window,
        'touch_both': lambda trial, i, w: _touch(trial, i),
        'short_of_stop_and_touch': lambda trial, i, w: (
            _short_of_stop(trial, i) and _touch(trial, i)
        ),
    }
    if point == 'after_load':
        result['short_of_stop_and_still'] = lambda trial, i, w: (
            _short_of_stop(trial, i) and _still_under_load(trial)
        )
    return result


def _width(name: str | None) -> float | None:
    if name is None:
        return None
    try:
        return float(load_library().get(name).width)
    except KeyError:
        pass
    if name.startswith('cylinder_d') and name[len('cylinder_d') :].isdigit():
        return int(name[len('cylinder_d') :]) / 1000.0  # legacy fixture: its diameter, mm
    return None


def evaluate(trials: Sequence[recording.Series]) -> dict[str, Any]:
    """Score every candidate against criterion v2, per gripper and decision point."""
    widths = {t.object_name: _width(t.object_name) for t in trials if t.object_name}
    result: dict[str, Any] = {
        'definitions': {
            'still': STILL,
            'touch_n': TOUCH_N,
            'grasp_epsilon_m': GRASP_EPSILON_M,
            'stall_window_s': STALL_WINDOW_S,
            'negative_kinds': list(NEGATIVE_KINDS),
            'franka_grasp_window_empty_closures': (
                'scored with an expected width of the smallest development object, '
                'as an application expecting an object would state it'
            ),
        },
        'grippers': {},
    }
    for gripper in ('franka_hand', 'robotiq_2f85'):
        scored = [
            t
            for t in trials
            if t.gripper == gripper
            and (t.kind in NEGATIVE_KINDS or t.kind == 'scenario')
            and t.classification not in EXCLUDED
        ]
        smallest = min(
            w for t in scored if t.object_name and (w := widths[t.object_name]) is not None
        )
        report: dict[str, Any] = {
            'truth': {
                str(c): sum((t.classification or t.kind) == c for t in scored)
                for c in sorted({t.classification or t.kind for t in scored})
            }
        }
        for point in POINTS:
            rows: dict[str, Any] = {}
            for name, rule in rules(point).items():
                counts = {'tp': 0, 'fn': 0, 'fp': 0, 'tn': 0, 'not_applicable': 0}
                errors: dict[str, list[str]] = {'false_positive': [], 'false_negative': []}
                by_class: dict[str, dict[str, int]] = {}
                for trial in scored:
                    width = widths.get(trial.object_name) if trial.object_name else smallest
                    verdict = rule(trial, decision_index(trial, point), width)
                    if verdict is None:
                        counts['not_applicable'] += 1
                        continue
                    retained = trial.classification == 'retained'
                    key = ('tp' if verdict else 'fn') if retained else ('fp' if verdict else 'tn')
                    counts[key] += 1
                    truth = trial.classification or trial.kind
                    by_class.setdefault(truth, {'said_retained': 0, 'said_not': 0})
                    by_class[truth]['said_retained' if verdict else 'said_not'] += 1
                    if key == 'fp':
                        errors['false_positive'].append(trial.trial_id)
                    elif key == 'fn':
                        errors['false_negative'].append(trial.trial_id)
                if counts['tp'] + counts['fn'] + counts['fp'] + counts['tn'] == 0:
                    continue
                rows[name] = {**counts, 'by_class': by_class, **errors}
            report[point] = rows
            report[f'{point}_out_of_range'] = {
                c: sum(
                    out_of_range(t, decision_index(t, point))
                    for t in scored
                    if (t.classification or t.kind) == c
                )
                for c in report['truth']
            }
        result['grippers'][gripper] = report
    return result


def main(argv: Sequence[str] | None = None) -> int:
    """Score the candidates; write retention_evidence.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=record.DEFAULT_CACHE)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    result = evaluate(record.load_or_record(args.cache))
    for gripper, report in result['grippers'].items():
        print(gripper, report['truth'])
        for point in POINTS:
            print(f'  {point} out of range:', report[f'{point}_out_of_range'])
            for name, row in report[point].items():
                print(
                    f'  {point:11} {name:24} tp {row["tp"]:3} fn {row["fn"]:3} '
                    f'fp {row["fp"]:3} tn {row["tn"]:3} n/a {row["not_applicable"]:3} '
                    f'{row["by_class"]}'
                )
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'retention_evidence.json'
    path.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

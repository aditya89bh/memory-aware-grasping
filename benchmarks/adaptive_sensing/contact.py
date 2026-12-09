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
Contact detection from application-visible and experimental signals (offline).

For every recorded development trial (record.py) runs each detector over
the samples of the measured motion (closing and the observation window;
for ``open_stop`` the reopening) and compares its first detection with the
evaluator's contact onset (first sample with a gripper-object contact
force). Evaluator data is used only for this offline assessment.

Detectors, each in one or a few settings:

- ``stall``: grasping_control.experimental.detection.StallDetector with
  the gateway's own stall velocity and goal tolerance
  (config/grippers.yaml), over a 50 ms, 100 ms or 1 s window (1 s is the
  gateway's stall timeout);
- ``velocity_drop``: finite-difference velocity below half the reference
  speed after exceeding it, short of the target;
- ``ramp_lag``: the fingers lag the nominal reference ramp by more than a
  threshold;
- ``effort`` (Robotiq only; its stock motor current is the partial
  equivalent): the simulated actuator torque at 95 % of its limit while
  the velocity estimate is below half the reference speed;
- ``touch_both`` / ``touch_any`` (instrumented gripper only): both pads, or
  either pad, above an assumed threshold.

Every detector is suppressed at the closed stop (``at_closed_stop``): an
empty closure ends there, and position cannot tell an object thinner than
the stop tolerance from the fingers meeting. ``stall_50ms_without_stop_gate``
shows what the stops do without it.

Scenario trials classified ``invalid_evaluation`` or ``invalid_placement``
are reported apart, not counted. A detection before the true onset is a
false positive (with one control period of slack, ``ONSET_SLACK``: the
evaluator samples the contact force once per period); none in an object
trial is a false negative; any in an empty-gripper trial is a false
positive.

    python benchmarks/adaptive_sensing/contact.py --cache CACHE --output results/adaptive_sensing
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterable, Sequence
from functools import partial
import json
from pathlib import Path
from typing import Any

from grasping_control.experimental import detection
from grasping_control.experimental.velocity import FiniteDifference
import numpy as np
import record
import series as recording

# The gateway's completion settings (config/grippers.yaml).
GOAL_TOLERANCE = {'franka_hand': 0.002, 'robotiq_2f85': 0.01}
STALL_VELOCITY = {'franka_hand': 0.001, 'robotiq_2f85': 0.05}
# The closed stop and how close to it counts as "at the stop": a Franka
# finger within 0.5 mm of 0; the Robotiq driver within 0.02 rad of the
# calibrated contact angle (0.776 rad) or past it. The thinnest development
# object (25 mm) stops the fingers far from either.
CLOSED_STOP = {'franka_hand': (0.0, 0.0005), 'robotiq_2f85': (0.776, 0.02)}
RAMP_LAGS = {'franka_hand': (0.0005, 0.001, 0.002), 'robotiq_2f85': (0.02, 0.05, 0.1)}
TOUCH_THRESHOLDS = (0.05, 0.5)  # N, assumptions (no calibrated pad)
EXCLUDED = ('invalid_evaluation', 'invalid_placement')
UNGATED = '_without_stop_gate'  # suffix: the detector is not suppressed at the closed stop
# The evaluator's contact force is sampled once per control period, so a
# contact made and momentarily released between samples is seen one period
# late: a detection up to one period before the sampled onset is on time.
ONSET_SLACK = 0.01  # s


def motion_phases(trial: recording.Series) -> tuple[str, ...]:
    """Return the phases of the measured motion."""
    return ('reopen', 'window') if trial.kind == 'open_stop' else ('close', 'window')


def contact_onset(trial: recording.Series) -> float | None:
    """Return the first stamp with gripper-object contact, from the opening on (evaluator)."""
    if 'contact_force' not in trial.columns:
        return None
    start = trial.phases['open'][0]
    for t, force in zip(trial.columns['t'], trial.columns['contact_force'], strict=True):
        if t > start and force > 0.0:
            return t
    return None


Detector = Callable[[float, float, int], bool]  # (stamp, position, sample index) -> detected


def _motion(
    detector: detection.StallDetector | detection.RampLagDetector, t: float, p: float, i: int
) -> bool:
    return detector.update(t, p)


def _touch(
    left: Sequence[float],
    right: Sequence[float],
    threshold: float,
    combine: Callable[[Iterable[bool]], bool],
    t: float,
    p: float,
    i: int,
) -> bool:
    return combine((left[i] > threshold, right[i] > threshold))


def detectors(trial: recording.Series) -> dict[str, Detector]:
    """Return a fresh instance of every detector for ``trial``."""
    gripper = trial.gripper
    command = detection.Command(
        trial.command['t0'],
        trial.command['start'],
        trial.command['target'],
        trial.command['speed'],
        trial.closing_sign,
    )
    result: dict[str, Detector] = {}
    for window in (0.05, 0.1, 1.0):
        stall = detection.StallDetector(
            command, STALL_VELOCITY[gripper] * window, window, GOAL_TOLERANCE[gripper]
        )
        result[f'stall_{int(window * 1000)}ms'] = partial(_motion, stall)
    ungated = detection.StallDetector(
        command, STALL_VELOCITY[gripper] * 0.05, 0.05, GOAL_TOLERANCE[gripper]
    )
    result[f'stall_50ms{UNGATED}'] = partial(_motion, ungated)
    difference = FiniteDifference()
    drop = detection.VelocityDropDetector(command, 0.5, GOAL_TOLERANCE[gripper])
    velocities: dict[int, float | None] = {}

    def velocity(t: float, p: float, i: int) -> float | None:
        if i not in velocities:
            velocities[i] = difference.update(t, p)
        return velocities[i]

    result['velocity_drop'] = lambda t, p, i: drop.update(p, velocity(t, p, i))
    for lag in RAMP_LAGS[gripper]:
        ramp = detection.RampLagDetector(command, lag)
        result[f'ramp_lag_{lag:g}'] = partial(_motion, ramp)
    if gripper == 'robotiq_2f85':
        limit = trial.command['effort']
        efforts = trial.columns['actuator_effort']

        def effort(t: float, p: float, i: int) -> bool:
            v = velocity(t, p, i)
            slow = v is not None and v * trial.closing_sign < 0.5 * command.speed
            remaining = command.remaining(p) > GOAL_TOLERANCE[gripper]
            return efforts[i] * trial.closing_sign >= 0.95 * limit and slow and remaining

        result['effort'] = effort
    left, right = trial.columns['touch_left'], trial.columns['touch_right']
    for threshold in TOUCH_THRESHOLDS:
        result[f'touch_both_{threshold:g}N'] = partial(_touch, left, right, threshold, all)
        result[f'touch_any_{threshold:g}N'] = partial(_touch, left, right, threshold, any)
    return result


def first_detections(trial: recording.Series) -> dict[str, float | None]:
    """Return each detector's first detection stamp in the measured motion (None: none)."""
    stop, tolerance = CLOSED_STOP[trial.gripper]
    phases = motion_phases(trial)
    found: dict[str, float | None] = {}
    active = detectors(trial)
    for index, (t, p) in enumerate(
        zip(trial.columns['t'], trial.columns['position'], strict=True)
    ):
        if not any(trial.phases[n][0] < t <= trial.phases[n][1] + 1e-9 for n in phases):
            continue
        blocked = detection.at_closed_stop(p, stop, trial.closing_sign, tolerance)
        for name, detector in active.items():
            hit = detector(t, p, index)  # always fed, so that its state stays current
            if hit and (not blocked or name.endswith(UNGATED)) and found.get(name) is None:
                found[name] = t
    return {name: found.get(name) for name in active}


def evaluate(trials: Sequence[recording.Series]) -> dict[str, Any]:
    """Return the per-detector confusion counts and latencies, per gripper."""
    table: dict[str, dict[str, dict[str, Any]]] = {}
    excluded: dict[str, int] = {}
    onsets_outside_motion = []
    for trial in trials:
        if trial.kind == 'scenario' and trial.classification in EXCLUDED:
            excluded[trial.gripper] = excluded.get(trial.gripper, 0) + 1
            continue
        onset = contact_onset(trial)
        if trial.kind == 'scenario' and onset is None:
            onsets_outside_motion.append(trial.trial_id)
            continue
        detections = first_detections(trial)
        for name, detected in detections.items():
            row = table.setdefault(trial.gripper, {}).setdefault(
                name,
                {
                    'object_trials': 0,
                    'detected': 0,
                    'missed': [],
                    'early': [],
                    'latencies': [],
                    'empty_trials': 0,
                    'false_alarms': [],
                    'by_class': {},
                },
            )
            if trial.kind != 'scenario':
                row['empty_trials'] += 1
                if detected is not None:
                    row['false_alarms'].append(trial.trial_id)
                continue
            row['object_trials'] += 1
            cls = row['by_class'].setdefault(trial.classification, {'trials': 0, 'detected': 0})
            cls['trials'] += 1
            if detected is None:
                row['missed'].append(trial.trial_id)
            elif onset is not None and detected < onset - ONSET_SLACK - 1e-9:
                row['early'].append(trial.trial_id)
            else:
                row['detected'] += 1
                cls['detected'] += 1
                row['latencies'].append(max(detected - (onset or 0.0), 0.0))
    summary: dict[str, Any] = {}
    for gripper, rows in table.items():
        summary[gripper] = {}
        for name, row in rows.items():
            latencies = np.asarray(row.pop('latencies'))
            row['missed_count'] = len(row['missed'])
            row['early_count'] = len(row['early'])
            row['false_alarm_count'] = len(row['false_alarms'])
            if latencies.size:
                row['latency_s'] = {
                    'median': float(np.median(latencies)),
                    'p95': float(np.percentile(latencies, 95)),
                    'max': float(latencies.max()),
                }
            summary[gripper][name] = row
    return {
        'excluded_non_physical_or_invalid_placement': excluded,
        'scenario_trials_without_contact': onsets_outside_motion,
        'detectors': summary,
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Evaluate every detector; write contact_detection.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=record.DEFAULT_CACHE)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    result = evaluate(record.load_or_record(args.cache))
    print('excluded:', result['excluded_non_physical_or_invalid_placement'])
    print('scenario trials without contact:', result['scenario_trials_without_contact'])
    for gripper, rows in result['detectors'].items():
        for name, row in rows.items():
            latency = row.get('latency_s', {})
            print(
                f'{gripper:13} {name:18} detected {row["detected"]:3}/{row["object_trials"]:3} '
                f'missed {row["missed_count"]:3} early {row["early_count"]:3} '
                f'false alarms {row["false_alarm_count"]}/{row["empty_trials"]} '
                f'latency median {latency.get("median", float("nan")):.3f} '
                f'p95 {latency.get("p95", float("nan")):.3f} s'
            )
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'contact_detection.json'
    path.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

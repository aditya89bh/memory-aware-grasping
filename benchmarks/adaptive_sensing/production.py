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
Replay the recorded development trials through the production sensing (04B C05).

    python benchmarks/adaptive_sensing/production.py --cache CACHE \
        --output results/adaptive_sensing

The 04A recording (record.py: 360 scenario trials and 18 empty, closed-stop
and open-stop closures, headless MuJoCo) is replayed sample by sample as
the application would see it: each sample becomes a joint state, goes
through the real gripper adapter (validity, out-of-range) and
grasping_control.sensing (velocity, contact, loss, retention evidence).
Evaluator columns (contact force, object pose) are used **only** to score
the result offline, never as an input.

Variants of the stream, each scored separately:

- ``nominal``: every 10 ms sample, velocity at 100 Hz;
- ``rate_50hz``: the same stream, velocity decimated to 50 Hz;
- ``quantised``: positions rounded to an assumed resolution (Robotiq 256
  counts over 0.8 rad; Franka 0.05 mm per finger), arithmetic, not a
  calibrated hardware figure;
- ``degraded``: communication faults, seeded: 10 % of joint states lost,
  10 % delivered twice, and every delivery received up to 50 ms late (the
  stamps are the joint states').

Scores: potential contact against the first evaluator contact (latency;
early detections; false alarms on empty and closed-stop closures);
potential loss during the load test against the evaluator's loss truth
(slip.py); post-load retention evidence against criterion v2 (with UNKNOWN
counted separately, never as agreement).
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
import json
from pathlib import Path
import random
import statistics
from typing import Any

from contact import contact_onset, EXCLUDED, ONSET_SLACK
from grasping_control.adapters.common import GripperAdapter, JointSample
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.records import ObservationSnapshot, Stamp
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_control.sensing.calibration import load_calibrations, SensingCalibration
from grasping_control.sensing.contact import ClosingCommand, ContactMonitor, DEFAULT_CONTACT
from grasping_control.sensing.observations import position_observation, PositionObservation
from grasping_control.sensing.retention import (
    DEFAULT_LOSS,
    LossMonitor,
    LossState,
    post_load_retention,
    RetentionEvidence,
)
from grasping_control.sensing.velocity import VelocityConfig, VelocityEstimator
import record
import series as recording
from slip import truth as load_truth

REPOSITORY = Path(__file__).resolve().parents[2]
CONFIG = REPOSITORY / 'ros2_ws/src/grasping_control/config'
JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': ('left_driver_joint',),
}
RESOLUTION = {'franka_hand': 0.00005, 'robotiq_2f85': 0.8 / 255}
VARIANTS = ('nominal', 'rate_50hz', 'quantised', 'degraded')
SEED = 4


def adapters() -> dict[str, GripperAdapter]:
    """Return the application's adapters (trajectory backend)."""
    catalog = load_capabilities(
        CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml')
    )
    return {
        'franka_hand': FrankaHandAdapter(catalog.get('franka_hand', 'trajectory')),
        'robotiq_2f85': RobotiqAdapter.with_calibration(
            catalog.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
        ),
    }


def _quantize(value: float, resolution: float) -> float:
    return round(value / resolution) * resolution


def deliveries(
    trial: recording.Series, variant: str, rng: random.Random
) -> Iterator[tuple[int, JointSample, float]]:
    """Yield (sample index, joint state, receipt time) as the application gets them."""
    t = trial.columns['t']
    columns = [trial.columns['position']] + (
        [trial.columns['position2']] if trial.gripper == 'franka_hand' else []
    )
    for i, stamp in enumerate(t):
        positions = tuple(c[i] for c in columns)
        if variant == 'quantised':
            positions = tuple(_quantize(p, RESOLUTION[trial.gripper]) for p in positions)
        sample = JointSample(stamp, JOINTS[trial.gripper], positions)
        if variant != 'degraded':
            yield i, sample, stamp
            continue
        draw = rng.random()
        if draw < 0.1:
            continue  # lost
        delay = rng.uniform(0.0, 0.05)
        yield i, sample, stamp + delay
        if draw > 0.9:
            yield i, sample, stamp + delay + 0.005  # delivered twice


def observe(
    adapter: GripperAdapter, calibration: SensingCalibration, sample: JointSample, received: float
) -> PositionObservation:
    """Return the application's position observation of ``sample``."""
    snapshot = ObservationSnapshot(
        adapter.observe(sample, received), adapter.backend, Stamp(received, received)
    )
    return position_observation(snapshot, calibration)


def _in(trial: recording.Series, stamp: float, first: str, last: str) -> bool:
    return trial.phases[first][0] < stamp <= trial.phases[last][1]


def replay(
    trial: recording.Series,
    variant: str,
    adapter: GripperAdapter,
    calibration: SensingCalibration,
) -> dict[str, Any]:
    """Return the production sensing results of one trial and stream variant."""
    rng = random.Random(f'{SEED}-{trial.trial_id}-{variant}')
    rate = 50.0 if variant == 'rate_50hz' else 100.0
    command = trial.command
    contact = ContactMonitor(
        calibration,
        ClosingCommand(command['start'], command['target'], command['speed'], command['t0']),
        DEFAULT_CONTACT[trial.gripper],
    )
    contact_velocity = VelocityEstimator(VelocityConfig(rate_hz=rate))
    loss_velocity = VelocityEstimator(VelocityConfig(rate_hz=rate))
    loaded = 'load' in trial.phases
    loss: LossMonitor | None = None
    reference: PositionObservation | None = None
    post: list[PositionObservation] = []
    result: dict[str, Any] = {'contact': None, 'states': {}, 'loss': None, 'invalid': 0}
    for _, sample, received in deliveries(trial, variant, rng):
        obs = observe(adapter, calibration, sample, received)
        stamp = sample.stamp
        result['invalid'] += not obs.valid
        if _in(trial, stamp, 'close', 'window'):
            assessment = contact.update(obs, contact_velocity.update(obs))
            state = assessment.state.value
            result['states'][state] = result['states'].get(state, 0) + 1
            if obs.valid:
                reference = obs
        if not loaded:
            continue
        if _in(trial, stamp, 'load', 'post'):
            if loss is None and reference is not None and reference.value is not None:
                loss = LossMonitor(calibration, reference.value, DEFAULT_LOSS[trial.gripper])
            assessed = None if loss is None else loss.update(obs, loss_velocity.update(obs))
            if assessed is not None and assessed.state is LossState.POTENTIAL_LOSS:
                result['loss'] = result['loss'] or stamp
        if _in(trial, stamp, 'post', 'post'):
            post.append(obs)
    first = contact.first_contact
    result['contact'] = None if first is None else first[0]
    result['contact_detector'] = None if first is None else first[1].value
    if loaded:
        evidence = post_load_retention(calibration, post, True, result['loss'])
        result['retention'] = evidence.evidence.value
        result['retention_reason'] = evidence.reason
    return result


def _stats(values: Sequence[float]) -> dict[str, float] | None:
    if not values:
        return None
    ordered = sorted(values)
    return {
        'min': ordered[0],
        'median': statistics.median(ordered),
        'p95': ordered[min(len(ordered) - 1, round(0.95 * (len(ordered) - 1)))],
        'max': ordered[-1],
    }


def evaluate(trials: Sequence[recording.Series]) -> dict[str, Any]:
    """Score every variant per gripper."""
    calibrations = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
    adapter = adapters()
    report: dict[str, Any] = {
        'definitions': {
            'variants': list(VARIANTS),
            'resolution': RESOLUTION,
            'degraded': '10 % lost, 10 % duplicated, 0-50 ms receipt delay (seeded)',
            'onset_slack_s': ONSET_SLACK,
            'contact': {g: vars(c) for g, c in DEFAULT_CONTACT.items()},
            'loss': {g: vars(c) for g, c in DEFAULT_LOSS.items()},
            'calibration': {g: vars(c) for g, c in calibrations.items()},
        },
        'variants': {},
    }
    for variant in VARIANTS:
        per_gripper: dict[str, Any] = {}
        for gripper in ('franka_hand', 'robotiq_2f85'):
            per_gripper[gripper] = _score(
                [t for t in trials if t.gripper == gripper],
                variant,
                adapter[gripper],
                calibrations[gripper],
            )
        report['variants'][variant] = per_gripper
    return report


def _score(
    trials: Sequence[recording.Series],
    variant: str,
    adapter: GripperAdapter,
    calibration: SensingCalibration,
) -> dict[str, Any]:
    contact: dict[str, Any] = {
        'trials': 0,
        'detected': 0,
        'missed': [],
        'early': [],
        'latency_s': [],
        'by_detector': {},
    }
    empty: dict[str, Any] = {'trials': 0, 'false_alarms': [], 'final_states': {}}
    loss: dict[str, Any] = {
        'loss_trials': 0,
        'detected': 0,
        'latency_s': [],
        'other_trials': 0,
        'false_positives': [],
    }
    retention: dict[str, Any] = {'agree': 0, 'disagree': [], 'unknown': [], 'scored': 0}
    for trial in trials:
        if trial.classification in EXCLUDED:
            continue
        result = replay(trial, variant, adapter, calibration)
        if trial.kind in ('empty', 'closed_stop'):
            empty['trials'] += 1
            if result['contact'] is not None:
                empty['false_alarms'].append(trial.trial_id)
            for state, count in result['states'].items():
                empty['final_states'][state] = empty['final_states'].get(state, 0) + count
            continue
        if trial.kind != 'scenario':
            continue
        contact['trials'] += 1
        onset = contact_onset(trial)
        detected = result['contact']
        if detected is None:
            contact['missed'].append(trial.trial_id)
        elif onset is not None and detected < onset - ONSET_SLACK:
            contact['early'].append(trial.trial_id)
        else:
            contact['detected'] += 1
            contact['latency_s'].append(detected - (onset or detected))
            name = result['contact_detector']
            contact['by_detector'][name] = contact['by_detector'].get(name, 0) + 1
        group = load_truth(trial)
        if group['group'] == 'loss':
            loss['loss_trials'] += 1
            if result['loss'] is not None:
                loss['detected'] += 1
                loss['latency_s'].append(result['loss'] - group['onset'])
        elif group['group'] in ('stable', 'slip', 'ambiguous'):
            loss['other_trials'] += 1
            if result['loss'] is not None:
                loss['false_positives'].append(trial.trial_id)
        evidence = result['retention']
        retained = trial.classification == 'retained'
        retention['scored'] += 1
        if evidence == RetentionEvidence.UNKNOWN.value:
            retention['unknown'].append(
                {'trial_id': trial.trial_id, 'reason': result['retention_reason']}
            )
        elif (evidence == RetentionEvidence.CONSISTENT_WITH_RETENTION.value) == retained:
            retention['agree'] += 1
        else:
            retention['disagree'].append(
                {
                    'trial_id': trial.trial_id,
                    'evidence': evidence,
                    'criterion_v2': trial.classification,
                }
            )
    contact['latency_s'] = _stats(contact['latency_s'])
    loss['latency_s'] = _stats(loss['latency_s'])
    return {'contact': contact, 'empty_closures': empty, 'loss': loss, 'retention': retention}


def main(argv: Sequence[str] | None = None) -> int:
    """Replay the cached recording and write production_sensing.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=record.DEFAULT_CACHE)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    trials = record.load_or_record(args.cache)
    report = evaluate(trials)
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'production_sensing.json'
    path.write_text(json.dumps(report, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    for variant, grippers in report['variants'].items():
        for gripper, score in grippers.items():
            c, e, lo, r = (score[k] for k in ('contact', 'empty_closures', 'loss', 'retention'))
            print(
                f'{variant:9} {gripper:13} contact {c["detected"]}/{c["trials"]} '
                f'early {len(c["early"])} missed {len(c["missed"])} '
                f'false alarms {len(e["false_alarms"])}/{e["trials"]} | '
                f'loss {lo["detected"]}/{lo["loss_trials"]} fp {len(lo["false_positives"])} | '
                f'retention agree {r["agree"]}/{r["scored"]} '
                f'disagree {len(r["disagree"])} unknown {len(r["unknown"])}'
            )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

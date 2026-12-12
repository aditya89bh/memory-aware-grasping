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
Joint-velocity estimation from stamped positions, against the true velocity (offline).

For every recorded development trial (record.py), feeds the actuated
joint's position samples to each estimator of
grasping_control.experimental.velocity, at 100, 50 and 25 Hz (every
first, second or fourth sample) and with the position quantised or not,
and compares the estimate at each sample with the simulator's true joint
velocity (evaluator data, used offline only):

- accuracy while closing (phases close and window): RMS and 95th
  percentile error, also relative to the commanded reference speed;
- noise while holding still (load, margin, post of retained trials): the
  estimate's standard deviation;
- delay at contact: when the estimate first falls below half the reference
  speed after exceeding it, minus when the true velocity does.

Quantisation: none (the simulation is exact), and the Robotiq's 256 counts
over 0.8 rad (an arithmetic figure from the vendor's stroke and register
width, to verify). No Franka resolution is documented, so none is assumed.

    python benchmarks/adaptive_sensing/velocity.py --cache CACHE --output results/adaptive_sensing
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import json
import math
from pathlib import Path
import statistics
from typing import Any

from grasping_control.experimental import velocity as estimators
import numpy as np
import record
import series as recording

RATES = {'100Hz': 1, '50Hz': 2, '25Hz': 4}
QUANTISATION = {
    'franka_hand': {'none': 0.0},
    'robotiq_2f85': {'none': 0.0, '256_counts': 0.8 / 255},
}
ESTIMATORS: dict[str, Callable[[], Any]] = {
    'finite_difference': estimators.FiniteDifference,
    'regression_30ms': lambda: estimators.WindowRegression(0.03),
    'regression_50ms': lambda: estimators.WindowRegression(0.05),
    'regression_100ms': lambda: estimators.WindowRegression(0.1),
    'low_pass_10ms': lambda: estimators.LowPass(0.01),
    'low_pass_30ms': lambda: estimators.LowPass(0.03),
}
MOTION_PHASES = ('close', 'window')
NO_ESTIMATE = 'no estimate: the window is shorter than the sample spacing'
HOLD_PHASES = ('load', 'margin', 'post')


def _in(t: float, phases: dict[str, tuple[float, float]], names: Sequence[str]) -> bool:
    return any(phases[n][0] < t <= phases[n][1] + 1e-9 for n in names if n in phases)


def _deceleration(times: Sequence[float], closing: Sequence[float], speed: float) -> float | None:
    armed = False
    for t, v in zip(times, closing, strict=True):
        if v > 0.5 * speed:
            armed = True
        elif armed:
            return t
    return None


def evaluate(
    trial: recording.Series, estimator: str, step: int, resolution: float
) -> dict[str, Any]:
    """Return one trial's errors for one estimator, rate and resolution."""
    t = trial.columns['t'][::step]
    position = trial.columns['position'][::step]
    truth = trial.columns['true_velocity'][::step]
    model = ESTIMATORS[estimator]()
    estimates = [
        model.update(s, estimators.quantize(p, resolution))
        for s, p in zip(t, position, strict=True)
    ]
    speed = trial.command['speed']
    sign = trial.closing_sign
    motion = [
        (e - v)
        for s, e, v in zip(t, estimates, truth, strict=True)
        if e is not None and _in(s, trial.phases, MOTION_PHASES)
    ]
    hold = [
        e
        for s, e in zip(t, estimates, strict=True)
        if e is not None and _in(s, trial.phases, HOLD_PHASES)
    ]
    in_motion = [i for i, s in enumerate(t) if _in(s, trial.phases, MOTION_PHASES)]
    times = [t[i] for i in in_motion]
    true_decel = _deceleration(times, [truth[i] * sign for i in in_motion], speed)
    est_decel = _deceleration(times, [(estimates[i] or 0.0) * sign for i in in_motion], speed)
    delay = None if true_decel is None or est_decel is None else est_decel - true_decel
    return {'motion_errors': motion, 'hold': hold, 'delay': delay, 'speed': speed}


def summarize(trials: Sequence[recording.Series]) -> list[dict[str, Any]]:
    """Return the accuracy table over every gripper, estimator, rate and resolution."""
    rows = []
    for gripper in sorted({t.gripper for t in trials}):
        mine = [t for t in trials if t.gripper == gripper]
        retained = [t for t in mine if t.classification == 'retained']
        for quant, resolution in QUANTISATION[gripper].items():
            for rate, step in RATES.items():
                for estimator in ESTIMATORS:
                    errors: list[float] = []
                    relative: list[float] = []
                    delays: list[float] = []
                    for trial in mine:
                        result = evaluate(trial, estimator, step, resolution)
                        errors += result['motion_errors']
                        relative += [abs(e) / result['speed'] for e in result['motion_errors']]
                        if result['delay'] is not None:
                            delays.append(result['delay'])
                    noise = []
                    for trial in retained:
                        hold = evaluate(trial, estimator, step, resolution)['hold']
                        if len(hold) > 1:
                            noise.append(statistics.pstdev(hold))
                    if not errors:
                        rows.append(
                            {
                                'gripper': gripper,
                                'quantisation': quant,
                                'rate': rate,
                                'estimator': estimator,
                                'motion_samples': 0,
                                'note': NO_ESTIMATE,
                            }
                        )
                        continue
                    absolute = np.abs(np.asarray(errors))
                    rows.append(
                        {
                            'gripper': gripper,
                            'quantisation': quant,
                            'rate': rate,
                            'estimator': estimator,
                            'motion_samples': len(errors),
                            'rms_error': float(math.sqrt(float(np.mean(np.square(errors))))),
                            'p95_abs_error': float(np.percentile(absolute, 95)),
                            'p95_relative_error': float(np.percentile(relative, 95)),
                            'hold_noise_std_median': float(np.median(noise)) if noise else None,
                            'hold_noise_std_max': float(np.max(noise)) if noise else None,
                            'contact_delay_s_median': float(np.median(delays)) if delays else None,
                            'contact_delay_s_p95': float(np.percentile(delays, 95))
                            if delays
                            else None,
                            'contact_events': len(delays),
                        }
                    )
    return rows


def main(argv: Sequence[str] | None = None) -> int:
    """Evaluate every estimator; write velocity_estimation.json."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--cache', type=Path, default=record.DEFAULT_CACHE)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    trials = record.load_or_record(args.cache)
    rows = summarize(trials)
    unit = {'franka_hand': 'm/s', 'robotiq_2f85': 'rad/s'}
    for row in rows:
        if not row['motion_samples']:
            print(
                f'{row["gripper"]:13} {row["quantisation"]:10} {row["rate"]:5} '
                f'{row["estimator"]:17} {row["note"]}'
            )
            continue
        print(
            f'{row["gripper"]:13} {row["quantisation"]:10} {row["rate"]:5} {row["estimator"]:17} '
            f'rms {row["rms_error"]:.4f} p95 {row["p95_abs_error"]:.4f} {unit[row["gripper"]]} '
            f'rel95 {row["p95_relative_error"]:.2f} noise {row["hold_noise_std_median"]:.5f} '
            f'delay {row["contact_delay_s_median"]}'
        )
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / 'velocity_estimation.json'
    payload = {
        'trials': len(trials),
        'units': unit,
        'truth': 'simulator joint velocity of the actuated joint (evaluator data, offline)',
        'rows': rows,
    }
    path.write_text(json.dumps(payload, indent=1) + '\n', encoding='utf-8')
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

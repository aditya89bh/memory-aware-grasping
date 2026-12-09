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
Audit the validity of the observations an application recorded.

Reads application records (application.jsonl or .jsonl.gz, written by the
application's TrialRecorder, e.g. by benchmarks/ros_retention/measure.py)
and checks, per gripper, the aperture observations the application saw:

- apertures outside the gripper's declared range (config/grippers.yaml via
  the capability catalogue), e.g. negative Franka apertures;
- observation stamps (simulation time) that go backwards or repeat within a
  trial;
- observation age (application's ROS clock at receipt minus the stamp) and
  the simulation's real-time factor (stamp advance over receipt advance);
- final command observations outside the range.

Application data only: no evaluator record is read. Prints the summary as
JSON (and writes it into ``--output`` if given).

    python benchmarks/observation_audit/audit.py \
        results/ros_retention/development_validation/application.jsonl.gz
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from collections.abc import Iterator, Sequence
import gzip
import json
from pathlib import Path
import statistics
import sys

# Nominal aperture ranges, m: Franka twice the finger joint range (0 to
# 0.04 m, config/grippers.yaml); Robotiq the 2F-85's 85 mm stroke.
APERTURE_RANGE = {'franka_hand': (0.0, 0.08), 'robotiq_2f85': (0.0, 0.085)}


def records(path: Path) -> Iterator[dict[str, object]]:
    """Yield the records of ``path`` (JSON lines, optionally gzip-compressed)."""
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt', encoding='utf-8') as stream:
        for line in stream:
            yield json.loads(line)


def _percentile(values: Sequence[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def audit(path: Path) -> dict[str, dict[str, object]]:
    """Return the per-gripper audit of the application records in ``path``."""
    out: dict[str, dict[str, object]] = {}
    data: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    counts: dict[str, dict[str, int]] = defaultdict(lambda: defaultdict(int))
    trials_out_of_range: dict[str, set[str]] = defaultdict(set)
    for record in records(path):
        gripper = str(record['gripper_id'])
        low, high = APERTURE_RANGE[gripper]
        observations = record['observations']
        assert isinstance(observations, list)
        previous: dict[str, float] | None = None
        for observation in observations:
            counts[gripper]['observations'] += 1
            aperture = observation.get('aperture_m')
            if aperture is not None:
                data[gripper]['aperture'].append(aperture)
                if not low <= aperture <= high:
                    counts[gripper]['out_of_range'] += 1
                    trials_out_of_range[gripper].add(str(record['trial_id']))
            data[gripper]['age'].append(float(observation['age_s']))
            if previous is not None:
                if observation['stamp'] < previous['stamp']:
                    counts[gripper]['stamp_backwards'] += 1
                elif observation['stamp'] == previous['stamp']:
                    counts[gripper]['stamp_repeated'] += 1
                received = observation['received_monotonic'] - previous['received_monotonic']
                if received > 0.0:
                    data[gripper]['real_time_factor'].append(
                        (observation['stamp'] - previous['stamp']) / received
                    )
            previous = observation
        commands = record['commands']
        assert isinstance(commands, list)
        for command in commands:
            final = (command.get('result') or {}).get('final_observation') or {}
            reading = final.get('observation', {}).get('readings', {}).get('aperture', {})
            value = reading.get('value')
            if value is not None and not low <= value <= high:
                counts[gripper]['final_out_of_range'] += 1
    for gripper, series in data.items():
        ages = series['age']
        factors = series['real_time_factor']
        out[gripper] = {
            **counts[gripper],
            'aperture_min_m': min(series['aperture']),
            'aperture_max_m': max(series['aperture']),
            'trials_out_of_range': sorted(trials_out_of_range[gripper]),
            'age_median_s': statistics.median(ages),
            'age_p99_s': _percentile(ages, 0.99),
            'age_max_s': max(ages),
            'real_time_factor_median': statistics.median(factors) if factors else None,
            'real_time_factor_p01': _percentile(factors, 0.01) if factors else None,
        }
    return out


def main(argv: Sequence[str] | None = None) -> int:
    """Audit one application record file and print the result as JSON."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('application', type=Path)
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args(argv)
    result = audit(args.application)
    text = json.dumps(result, indent=2, sort_keys=True)
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
        (args.output / f'{args.application.name.split(".")[0]}_audit.json').write_text(
            text + '\n', encoding='utf-8'
        )
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())

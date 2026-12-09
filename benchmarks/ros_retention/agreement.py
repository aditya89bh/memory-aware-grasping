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
Compare retention measured headless and through ROS 2, scenario by scenario.

Joins headless.jsonl (headless.py) and evaluation.jsonl (measure.py) by
trial id: both are evaluator records of the same scenarios. Reports, per
gripper and load, how often the labels agree; every disagreement with the
displacements before and under the load on each side; and, for scenarios
retained on both sides, how much the displacement under load differs.
Application records are not read.

    python benchmarks/ros_retention/agreement.py results/ros_retention/development_validation
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from collections.abc import Sequence
import json
from pathlib import Path
import statistics
import sys


def load(path: Path) -> dict[str, dict[str, object]]:
    """Return the evaluator records of ``path`` by trial id."""
    records = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        records[str(record['trial_id'])] = record
    return records


def _measurement(record: dict[str, object], name: str) -> float:
    measurements = record['measurements']
    assert isinstance(measurements, dict)
    return float(measurements[name])


def compare(
    headless: dict[str, dict[str, object]], ros: dict[str, dict[str, object]]
) -> dict[str, object]:
    """Return the comparison of the scenarios present in both."""
    common = sorted(set(headless) & set(ros))
    groups: dict[str, dict[str, int]] = defaultdict(lambda: defaultdict(int))
    disagreements = []
    differences: dict[str, list[float]] = defaultdict(list)
    for trial in common:
        h, r = headless[trial], ros[trial]
        key = f'{h["gripper"]}/{trial.rsplit("-", 1)[1]}'
        pair = f'{h["label"]}/{r["label"]}'
        groups[key][pair] += 1
        if h['label'] != r['label']:
            disagreements.append(
                {
                    'trial_id': trial,
                    'headless': h['label'],
                    'ros2': r['label'],
                    'headless_before_load_m': _measurement(h, 'displacement_before_load_m'),
                    'ros2_before_load_m': _measurement(r, 'displacement_before_load_m'),
                    'headless_under_load_m': _measurement(h, 'displacement_under_load_m'),
                    'ros2_under_load_m': _measurement(r, 'displacement_under_load_m'),
                }
            )
        elif h['label'] == 'retained':
            differences[str(h['gripper'])].append(
                _measurement(r, 'displacement_under_load_m')
                - _measurement(h, 'displacement_under_load_m')
            )
    agree = sum(
        count
        for pairs in groups.values()
        for pair, count in pairs.items()
        if pair.split('/')[0] == pair.split('/')[1]
    )
    return {
        'scenarios': {
            'headless': len(headless),
            'ros2': len(ros),
            'compared': len(common),
            'missing_in_ros2': len(set(headless) - set(ros)),
        },
        'agreement': {'agree': agree, 'disagree': len(common) - agree},
        'by_gripper_and_load': {key: dict(pairs) for key, pairs in sorted(groups.items())},
        'retained_displacement_difference_m': {
            gripper: {
                'count': len(values),
                'median': statistics.median(values),
                'median_abs': statistics.median(abs(v) for v in values),
                'max_abs': max(abs(v) for v in values),
            }
            for gripper, values in sorted(differences.items())
            if values
        },
        'disagreements': disagreements,
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Compare the two record files of a results directory."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    arguments = parser.parse_args(argv)
    result = compare(
        load(arguments.directory / 'headless.jsonl'),
        load(arguments.directory / 'evaluation.jsonl'),
    )
    (arguments.directory / 'comparison.json').write_text(
        json.dumps(result, indent=2) + '\n', encoding='utf-8'
    )
    print(json.dumps({k: v for k, v in result.items() if k != 'disagreements'}, indent=2))
    for item in result['disagreements']:  # type: ignore[attr-defined]
        print(item)
    return 0


if __name__ == '__main__':
    sys.exit(main())

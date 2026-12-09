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
Compare the scenario-v2 retention results: headless against ROS 2, v1 against v2.

Reads, from one result directory of ``--scenarios v2`` runs:
``evaluation_v2.jsonl`` and ``evaluation_v1.jsonl`` (measure.py: the same
ROS 2 trials under criterion v2 and v1) and ``headless_v2.jsonl``
(headless.py, aligned trial, criterion v2). Evaluator records only. Writes
comparison_v2.json with:

- the v2 classifications per split and gripper (ROS 2 and headless);
- ROS 2 v1 label against v2 classification on the same trials;
- headless against ROS 2 v2 classification, with agreement on retained
  versus not retained, per gripper and load, and every disagreement.

    python benchmarks/ros_retention/compare_v2.py results/ros_retention/v2_development_validation
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
import json
from pathlib import Path
import sys

from grasping_simulation.experimental_scenarios import load_scenarios, V2_FILE


def load(path: Path) -> dict[str, dict[str, object]]:
    """Return the records of ``path`` by trial id."""
    out = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        record = json.loads(line)
        out[str(record['trial_id'])] = record
    return out


def _load_name(trial_id: str) -> str:
    return trial_id.rsplit('-', 1)[1]


def compare(directory: Path) -> dict[str, object]:
    """Return the comparisons of the v2 result files in ``directory``."""
    scenarios = load_scenarios(V2_FILE)
    ros = load(directory / 'evaluation_v2.jsonl')
    ros_v1 = load(directory / 'evaluation_v1.jsonl')
    headless = load(directory / 'headless_v2.jsonl')
    classes: Counter[tuple[str, str, str, str]] = Counter()
    for source, records in (('ros2', ros), ('headless', headless)):
        for record in records.values():
            split = scenarios.split_of(str(record['object_name']))
            classes[(source, split, str(record['gripper']), str(record['classification']))] += 1
    criteria: Counter[tuple[str, str]] = Counter()
    for trial, record in ros.items():
        criteria[(str(ros_v1[trial]['label']), str(record['classification']))] += 1
    agreement: Counter[tuple[str, str, bool]] = Counter()
    disagreements = []
    same_class = 0
    for trial, record in ros.items():
        other = headless.get(trial)
        if other is None:
            continue
        ros_kept = record['classification'] == 'retained'
        headless_kept = other['classification'] == 'retained'
        agreement[(str(record['gripper']), _load_name(trial), ros_kept == headless_kept)] += 1
        same_class += record['classification'] == other['classification']
        if ros_kept != headless_kept:
            disagreements.append(
                {
                    'trial_id': trial,
                    'ros2': record['classification'],
                    'ros2_reason': record['reason'],
                    'headless': other['classification'],
                    'headless_reason': other['reason'],
                }
            )
    joined = sum(agreement.values())
    return {
        'scenario_set': scenarios.version,
        'trials': {'ros2': len(ros), 'headless': len(headless), 'joined': joined},
        'classifications': [
            {'source': a, 'split': b, 'gripper': c, 'classification': d, 'trials': n}
            for (a, b, c, d), n in sorted(classes.items())
        ],
        'ros2_v1_label_vs_v2_classification': [
            {'v1_label': a, 'v2_classification': b, 'trials': n}
            for (a, b), n in sorted(criteria.items())
        ],
        'headless_vs_ros2': {
            'retained_agreement': sum(n for (_, _, agree), n in agreement.items() if agree),
            'same_classification': same_class,
            'by_gripper_and_load': [
                {'gripper': g, 'load': load_name, 'agree': agree, 'trials': n}
                for (g, load_name, agree), n in sorted(agreement.items())
            ],
            'disagreements': disagreements,
        },
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Compare and write comparison_v2.json; print the headline numbers."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('directory', type=Path)
    args = parser.parse_args(argv)
    result = compare(args.directory)
    (args.directory / 'comparison_v2.json').write_text(
        json.dumps(result, indent=2) + '\n', encoding='utf-8'
    )
    versus = result['headless_vs_ros2']
    assert isinstance(versus, dict)
    trials = result['trials']
    assert isinstance(trials, dict)
    print(
        f'headless vs ROS 2: {versus["retained_agreement"]}/{trials["joined"]} agree on '
        f'retained; {versus["same_classification"]} same classification; '
        f'{len(versus["disagreements"])} disagreements'
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())

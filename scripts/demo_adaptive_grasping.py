#!/usr/bin/env python3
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
Demonstrate the adaptive and the conventional controller on both simulated grippers.

Runs benchmarks/adaptive_grasping/benchmark.py (full ROS 2 and MuJoCo loop,
scenario set v2, load during the observation window) with each policy on
a few paired **development** scenarios per gripper, each policy in its
own ROS 2 domain, and prints what each policy did beside the evaluator's
retention label:

    python scripts/demo_adaptive_grasping.py --output /tmp/adaptive_demo

Needs ROS 2 and the workspace sourced and the dev virtualenv active. The
application columns (termination, final effort limit, adjustments,
application outcome) are what the controller knew; the evaluator column
is criterion v2, never given to the application. An effort limit is a
setting, not a measured force; ``unknown`` application outcomes are the
expected result (no retention sensor exists in the simulation).
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable, Mapping
import gzip
import json
import os
from pathlib import Path
import subprocess
import sys

REPOSITORY = Path(__file__).resolve().parents[1]
BENCHMARK = REPOSITORY / 'benchmarks' / 'adaptive_grasping' / 'benchmark.py'
DOMAIN_BASE = 140
POLICIES = ('conventional', 'adaptive')
GRIPPERS = ('franka_hand', 'robotiq_2f85')
# Development scenarios only (never validation or reserved ones in a demo).
OBJECTS = ('cyl_s040_h060_m0250_f050', 'box_s030_h050_m0300_f050')
LOADS = ('down_10n', 'lateral_2n5')


def run_policy(policy: str, output: Path, domain: int, timeout_s: float) -> Path:
    """Run the demo scenarios with ``policy``; return its output directory."""
    directory = output / policy
    command = [sys.executable, str(BENCHMARK), '--policy', policy, '--split', 'development']
    for gripper in GRIPPERS:
        command += ['--gripper', gripper]
    for name in OBJECTS:
        command += ['--object', name]
    for load in LOADS:
        command += ['--load', load]
    command += ['--repetitions', '1', '--output', str(directory)]
    environment = {**os.environ, 'ROS_DOMAIN_ID': str(domain)}
    subprocess.run(command, env=environment, check=True, timeout=timeout_s)
    return directory


def _lines(path: Path) -> list[dict[str, object]]:
    packed = path.with_name(path.name + '.gz')
    if path.exists():
        text = path.read_text(encoding='utf-8')
    elif packed.exists():
        text = gzip.decompress(packed.read_bytes()).decode('utf-8')
    else:
        return []
    return [json.loads(line) for line in text.splitlines() if line.strip()]


def rows(directory: Path) -> dict[str, dict[str, object]]:
    """Return each trial's application and evaluator columns by trial id."""
    evaluations = {str(e['trial_id']): e for e in _lines(directory / 'evaluation_v2.jsonl')}
    found = {}
    for record in _lines(directory / 'application.jsonl'):
        policy = record['policy']
        assert isinstance(policy, dict)
        outcome = record.get('outcome') or {}
        assert isinstance(outcome, dict)
        trial = str(record['trial_id'])
        evaluation = evaluations.get(trial, {})
        found[trial] = {
            'termination': policy.get('termination') or '-',
            'final_effort': policy.get('final_effort', 'frozen'),
            'adjustments': policy.get('adjustment_count', 0),
            'application': outcome.get('label', 'none'),
            'evaluator': evaluation.get('classification', 'missing'),
        }
    return found


def summary(results: Mapping[str, Mapping[str, Mapping[str, object]]]) -> str:
    """Return the paired table (one line per trial and policy)."""
    lines = [
        'trial | policy | termination | effort limit | adjustments | application | evaluator',
        '--- | --- | --- | --- | --- | --- | ---',
    ]
    trials: Iterable[str] = sorted({t for by_trial in results.values() for t in by_trial})
    for trial in trials:
        for policy in POLICIES:
            row = results.get(policy, {}).get(trial)
            if row is None:
                lines.append(f'{trial} | {policy} | not run | | | |')
                continue
            lines.append(
                f'{trial} | {policy} | {row["termination"]} | {row["final_effort"]} | '
                f'{row["adjustments"]} | {row["application"]} | {row["evaluator"]}'
            )
    lines.append(
        "application outcomes are the controller's own (unknown without a retention sensor); "
        'the evaluator label is criterion v2 and never reaches the application'
    )
    return '\n'.join(lines)


def main(argv: list[str] | None = None) -> int:
    """Run both policies and print the table."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=1800.0)
    arguments = parser.parse_args(argv)
    results = {}
    for index, policy in enumerate(POLICIES):
        directory = run_policy(policy, arguments.output, DOMAIN_BASE + index, arguments.timeout)
        results[policy] = rows(directory)
    text = summary(results)
    (arguments.output / 'summary.md').write_text(text + '\n', encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())

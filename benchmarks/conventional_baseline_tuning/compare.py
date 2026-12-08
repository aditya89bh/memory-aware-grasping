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
Compare a fresh tuning run with the committed baseline results.

    python benchmarks/conventional_baseline_tuning/compare.py <fresh results directory>

For each committed result file (results/conventional_baseline_tuning), the
fresh file of the same name must exist and agree: the same selection
(development), the same profile file (SHA-256; held-out only: development
results were run before the selection was copied into the file, and the
grid replaces speed and effort anyway), and, trial by trial, the same
native parameters and the same evaluator label. Continuous quantities may
differ by small amounts between builds and are compared with tolerances. Exit status 1 lists every
difference: the committed baseline is no longer reproduced and must not be
changed silently.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Any

HERE = Path(__file__).resolve().parent
COMMITTED = HERE.parents[1] / 'results' / 'conventional_baseline_tuning'
TOLERANCES = {  # absolute
    'closing_duration_s': 0.05,
    'displacement_under_load_m': 0.002,
    'contact_force_n': 1.0,
    'opened': 1e-9,  # native open position, from the profile file
    'target': 1e-9,  # native closing target, from the profile file
}
TRIAL_KEYS = ('object_name', 'repetition', 'speed', 'effort', 'label')


def compare_file(committed: dict[str, Any], fresh: dict[str, Any]) -> list[str]:
    """Return the differences between a committed and a fresh result file."""
    problems = []
    for key in ('gripper', 'split', 'objects'):
        if committed[key] != fresh[key]:
            problems.append(f'{key}: {committed[key]!r} != {fresh[key]!r}')
    if committed['split'] == 'held_out' and (
        committed['profiles']['sha256'] != fresh['profiles']['sha256']
    ):
        problems.append('the profile file differs from the one the held-out results used')
    if committed.get('selection') != fresh.get('selection'):
        problems.append(f'selection: {committed.get("selection")} != {fresh.get("selection")}')
    if len(committed['trials']) != len(fresh['trials']):
        return [*problems, f'{len(committed["trials"])} != {len(fresh["trials"])} trials']
    for index, (old, new) in enumerate(zip(committed['trials'], fresh['trials'], strict=True)):
        for key in TRIAL_KEYS:
            if old[key] != new[key]:
                problems.append(f'trial {index}: {key} {old[key]!r} != {new[key]!r}')
        for key, tolerance in TOLERANCES.items():
            if not math.isclose(old[key], new[key], abs_tol=tolerance):
                problems.append(f'trial {index}: {key} {old[key]} != {new[key]} (±{tolerance})')
    return problems


def main(argv: list[str] | None = None) -> int:
    """Compare every committed result file with its fresh counterpart."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('fresh', type=Path, help='directory of the fresh run')
    parser.add_argument('--committed', type=Path, default=COMMITTED)
    arguments = parser.parse_args(argv)
    files = sorted(arguments.committed.glob('*.json'))
    if not files:
        print(f'no committed results in {arguments.committed}')
        return 1
    failed = False
    for path in files:
        fresh_path = arguments.fresh / path.name
        if not fresh_path.exists():
            print(f'{path.name}: no fresh result')
            failed = True
            continue
        problems = compare_file(
            json.loads(path.read_text(encoding='utf-8')),
            json.loads(fresh_path.read_text(encoding='utf-8')),
        )
        print(f'{path.name}: {"reproduced" if not problems else "DIFFERS"}')
        for problem in problems:
            print(f'  {problem}')
        failed |= bool(problems)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

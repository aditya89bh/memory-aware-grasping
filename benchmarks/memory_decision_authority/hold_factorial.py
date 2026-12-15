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
Analysis of the holding-effort factorial collection (06B follow-up).

Reads the factorial's per-gripper directories
(``results/experience_collection/sim_supervised_hold_v1/<gripper>/``:
``application.jsonl[.gz]``, ``evaluation_v2.jsonl``) and, read-only, the
frozen 600-trial collection's baseline trials (initial and holding effort
at the frozen values) to complete each context's hold sweep. Runs
nothing; criterion v2 classifications are read offline.

Reports, per gripper:

- per (stage, initial, target hold): trials, retained, physical failures,
  invalid evaluations, executed final effort, adjustments, **truncated**
  trials (the executed final effort is not the target hold: the hold
  rule stopped early, e.g. on a refused adjustment), recovery and
  duration;
- Stage A hold sweeps per context (target hold low / baseline / high at
  the baseline initial effort): whether the sweep is complete (every
  level stored with a valid evaluation and reached), and the retention
  pattern across the three levels, i.e. in how many contexts the hold
  choice changed retention;
- Stage B corners (initial low/high x hold low/high on down_10n).

Every count carries its denominator. Descriptive only: one trial per
cell and context.

    python benchmarks/memory_decision_authority/hold_factorial.py \
        --output results/memory_decision_authority/hold_factorial/analysis.json
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from collections.abc import Iterator, Mapping, Sequence
import gzip
import json
from pathlib import Path
import statistics
import sys
from typing import Any

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
ANALYSIS = 'hold-factorial-analysis/1'
FACTORIAL = REPOSITORY / 'results' / 'experience_collection' / 'sim_supervised_hold_v1'
HISTORY = REPOSITORY / 'results' / 'experience_collection' / 'sim_supervised_v1'
GRIPPERS = {
    # baseline initial, baseline hold, Stage A holds (low, high)
    'franka_hand': (20.0, 30.0, (20.0, 40.0)),
    'robotiq_2f85': (2.5, 3.5, (2.5, 4.5)),
}
RETAINED, INVALID = 'retained', 'invalid_evaluation'
TOLERANCE = 1e-9


def _lines(path: Path) -> Iterator[dict[str, Any]]:
    packed = path.with_name(path.name + '.gz')
    if not path.exists() and not packed.exists():
        return
    with (
        path.open(encoding='utf-8') if path.exists() else gzip.open(packed, 'rt', encoding='utf-8')
    ) as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def load(directory: Path) -> dict[str, dict[str, Any]]:
    """Return each trial's row (efforts, outcome, execution) by trial id."""
    evaluations = {str(r['trial_id']): r for r in _lines(directory / 'evaluation_v2.jsonl')}
    rows: dict[str, dict[str, Any]] = {}
    for record in _lines(directory / 'application.jsonl'):
        trial = str(record['trial_id'])
        policy = record['policy']
        initial = policy['initial_parameters']
        evaluation = evaluations.get(trial)
        classification = 'not_evaluated' if evaluation is None else evaluation['classification']
        final = policy.get('final_effort')
        rows[trial] = {
            'trial_id': trial,
            'context': trial.rsplit('-e', 1)[0],
            'load': trial.rsplit('-e', 1)[0].rsplit('-', 1)[1],
            'initial': float(initial['effort']),
            'hold': float(initial['hold_effort']),
            'final': None if final is None else float(final),
            'adjustments': int(policy.get('adjustment_count', 0)),
            'refused': [
                str(a.get('code')) for a in policy.get('adjustments', []) if not a.get('applied')
            ],
            'classification': classification,
            'duration_s': float(record['duration_s']),
            'recovery_required': policy.get('final_state') == 'recovery_required',
            'termination': str(policy.get('termination') or '-'),
        }
    return rows


def _reached(row: Mapping[str, Any]) -> bool:
    return row['final'] is not None and abs(row['final'] - row['hold']) <= TOLERANCE


def _cell(rows: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    n = len(rows)
    finals = [r['final'] for r in rows if r['final'] is not None]
    return {
        'trials': n,
        'retained': sum(r['classification'] == RETAINED for r in rows),
        'physical_failures': sum(r['classification'] not in (RETAINED, INVALID) for r in rows),
        'invalid_evaluations': sum(r['classification'] == INVALID for r in rows),
        'classifications': dict(sorted(Counter(r['classification'] for r in rows).items())),
        'final_effort': dict(sorted(Counter(f'{f:g}' for f in finals).items())),
        'truncated': sum(not _reached(r) for r in rows),
        'refused_adjustments': dict(
            sorted(Counter(code for r in rows for code in r['refused']).items())
        ),
        'adjustments': sum(r['adjustments'] for r in rows),
        'recovery_required': sum(r['recovery_required'] for r in rows),
        'mean_duration_s': statistics.fmean(r['duration_s'] for r in rows) if rows else None,
    }


def stage(row: Mapping[str, Any], gripper: str) -> str:
    """Return the factorial stage of a trial (A: baseline initial effort)."""
    return 'A' if abs(row['initial'] - GRIPPERS[gripper][0]) <= TOLERANCE else 'B'


def analyse_gripper(
    gripper: str, factorial: Mapping[str, Mapping[str, Any]], history: Mapping[str, Any]
) -> dict[str, Any]:
    """Return the factorial analysis of one gripper."""
    base_initial, base_hold, (low, high) = GRIPPERS[gripper]
    cells: dict[str, list[Mapping[str, Any]]] = defaultdict(list)
    for row in factorial.values():
        cells[f'{stage(row, gripper)} e{row["initial"]:g} h{row["hold"]:g}'].append(row)
    baseline = {
        r['context']: r
        for r in history.values()
        if abs(r['initial'] - base_initial) <= TOLERANCE
        and abs(r['hold'] - base_hold) <= TOLERANCE
    }
    sweeps: dict[str, dict[str, Any]] = {}
    for row in factorial.values():
        if stage(row, gripper) == 'A':
            sweeps.setdefault(row['context'], {})[f'{row["hold"]:g}'] = row
    patterns: Counter[str] = Counter()
    complete = 0
    incomplete: dict[str, list[str]] = {}
    lowest: Counter[str] = Counter()
    for context in sorted(set(sweeps) | set(baseline)):
        levels = dict(sweeps.get(context, {}))
        if context in baseline:
            levels[f'{base_hold:g}'] = baseline[context]
        order = [f'{v:g}' for v in (low, base_hold, high)]
        problems = [
            f'{h}: ' + ('missing' if h not in levels else levels[h]['classification'])
            for h in order
            if h not in levels or levels[h]['classification'] in (INVALID, 'not_evaluated')
        ]
        problems += [
            f'{h}: target not reached' for h in order if h in levels and not _reached(levels[h])
        ]
        if problems:
            incomplete[context] = problems
            continue
        complete += 1
        pattern = ''.join('R' if levels[h]['classification'] == RETAINED else 'x' for h in order)
        patterns[pattern] += 1
        retained = [h for h in order if levels[h]['classification'] == RETAINED]
        lowest[retained[0] if retained else 'none'] += 1
    return {
        'trials': len(factorial),
        'cells': {k: _cell(v) for k, v in sorted(cells.items())},
        'all': _cell(list(factorial.values())),
        'stage_a_sweeps': {
            'hold_levels': [low, base_hold, high],
            'baseline_trials_from_history': len(baseline),
            'contexts': len(set(sweeps) | set(baseline)),
            'complete': complete,
            'incomplete': incomplete,
            'retention_patterns_low_base_high': dict(sorted(patterns.items())),
            'hold_choice_changes_retention': sum(
                v for k, v in patterns.items() if len(set(k)) > 1
            ),
            'lowest_retaining_hold': dict(sorted(lowest.items())),
        },
    }


def analyse(factorial: Path = FACTORIAL, history: Path = HISTORY) -> dict[str, Any]:
    """Return the factorial analysis of both grippers."""
    report: dict[str, Any] = {'analysis': ANALYSIS, 'factorial': str(factorial), 'grippers': {}}
    for gripper in GRIPPERS:
        rows = load(factorial / gripper)
        if rows:
            report['grippers'][gripper] = analyse_gripper(gripper, rows, load(history / gripper))
    return report


def main(argv: Sequence[str] | None = None) -> int:
    """Analyse the factorial."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--factorial', type=Path, default=FACTORIAL)
    parser.add_argument('--history', type=Path, default=HISTORY)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    report = analyse(args.factorial, args.history)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    for gripper, entry in report['grippers'].items():
        print(
            gripper,
            json.dumps(
                entry['stage_a_sweeps']
                | {'incomplete': len(entry['stage_a_sweeps']['incomplete'])}
            ),
        )
        for name, cell in entry['cells'].items():
            print(
                f'  {name}: {cell["retained"]}/{cell["trials"]} retained, '
                f'{cell["truncated"]} truncated, final {cell["final_effort"]}'
            )
    return 0


if __name__ == '__main__':
    sys.exit(main())

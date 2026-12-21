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
Reconcile the counts of the C08 bench laser validation from its raw files (05C).

Reads only the recorded files of ``results/outcome_sensing/validation``
(``sensing.jsonl``: the bench verdicts; ``evaluation_v2.jsonl``: the
offline reference) and counts, per subset and gripper, every trial once:

- trials, split into grasp trials and empty closures;
- reference-valid successes and failures (criterion v2 retained, or one of
  its failure classes);
- invalid evaluations: v2 refused to label (``invalid_evaluation``,
  ``invalid_placement``);
- bench verdicts: success, failure, unknown;
- TP, TN, FP (false success), FN (false failure) over the reference-valid
  trials, and the unknowns among them.

It changes no recorded file. It explains the figure "9 valid failures" of
the 05B documents: the C08 analysis counted 9 bench **failure verdicts** in
its failure latency and invalid-observation tallies; 2 of them are trials v2
labels ``invalid_evaluation``, so 7 are reference-valid failures.

    python benchmarks/outcome_sensing/reconcile_validation.py \
        results/outcome_sensing/validation
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterable, Sequence
import json
from pathlib import Path
import sys

RECONCILIATION = 'bench-laser-validation-reconciliation/1'
SUCCESS = 'retained'
FAILURES = frozenset(
    {
        'lost_during_grasp',
        'lost_during_support_removal',
        'lost_during_load',
        'excessive_displacement',
    }
)
INVALID = frozenset({'invalid_evaluation', 'invalid_placement'})


def _rows(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]


def reference(classification: str) -> str:
    """Return ``success``, ``failure`` or ``invalid`` for a criterion v2 class."""
    if classification == SUCCESS:
        return 'success'
    if classification in FAILURES:
        return 'failure'
    if classification in INVALID:
        return 'invalid'
    raise ValueError(f'unknown criterion v2 class {classification!r}')


def joined(directory: Path) -> list[dict[str, object]]:
    """Return one row per trial: the bench verdict beside its offline reference."""
    sensing = _rows(directory / 'sensing.jsonl')
    evaluations: dict[str, list[dict[str, object]]] = {}
    for row in _rows(directory / 'evaluation_v2.jsonl'):
        evaluations.setdefault(str(row['trial_id']), []).append(row)
    trials = []
    for row in sensing:
        trial_id = str(row['trial_id'])
        found = evaluations.get(trial_id, [])
        if len(found) != 1:
            raise ValueError(f'{trial_id}: {len(found)} reference evaluations')
        assessment = row['assessment']
        assert isinstance(assessment, dict)
        classification = str(found[0]['classification'])
        trials.append(
            {
                'trial_id': trial_id,
                'subset': row['subset'],
                'gripper': row['gripper'],
                'object_name': row['object_name'],
                'load': row['load'],
                'case': row['case'],
                'classification': classification,
                'reference': reference(classification),
                'bench': assessment['outcome'],
            }
        )
    if len({t['trial_id'] for t in trials}) != len(trials):
        raise ValueError('duplicate trial ids')
    if len(trials) != sum(len(v) for v in evaluations.values()):
        raise ValueError('reference evaluations without a bench verdict')
    return trials


def counts(trials: Iterable[dict[str, object]]) -> dict[str, object]:
    """Return the reconciled counts of ``trials``."""
    rows = list(trials)
    grasp = [t for t in rows if t['case'] == 'grasp']
    empty = [t for t in rows if t['case'] == 'empty_closure']
    valid = [t for t in grasp if t['reference'] != 'invalid']
    pairs = Counter((t['reference'], t['bench']) for t in valid)
    failures = [t for t in valid if t['reference'] == 'failure']
    return {
        'trials': len(rows),
        'grasp_trials': len(grasp),
        'empty_closures': len(empty),
        'empty_closure_bench': dict(Counter(str(t['bench']) for t in empty)),
        'empty_closure_reference': dict(Counter(str(t['classification']) for t in empty)),
        'valid_reference_successes': sum(1 for t in valid if t['reference'] == 'success'),
        'valid_reference_failures': len(failures),
        'invalid_evaluations': sum(1 for t in grasp if t['reference'] == 'invalid'),
        'invalid_evaluation_bench': dict(
            Counter(str(t['bench']) for t in grasp if t['reference'] == 'invalid')
        ),
        'bench_verdicts': dict(Counter(str(t['bench']) for t in rows)),
        'bench_failure_verdicts_on_grasp_trials': sum(1 for t in grasp if t['bench'] == 'failure'),
        'TP': pairs[('success', 'success')],
        'TN': pairs[('failure', 'failure')],
        'FP_false_success': pairs[('failure', 'success')],
        'FN_false_failure': pairs[('success', 'failure')],
        'unknown_on_valid_success': pairs[('success', 'unknown')],
        'unknown_on_valid_failure': pairs[('failure', 'unknown')],
        'valid_failure_classes': dict(Counter(str(t['classification']) for t in failures)),
        'valid_failure_objects': dict(
            Counter(f'{t["gripper"]}/{t["object_name"]}' for t in failures)
        ),
    }


def reconcile(directory: Path) -> dict[str, object]:
    """Return the reconciliation of the C08 validation in ``directory``."""
    trials = joined(directory)
    groups: dict[str, object] = {}
    for subset in sorted({str(t['subset']) for t in trials}):
        for gripper in sorted({str(t['gripper']) for t in trials}):
            chosen = [t for t in trials if t['subset'] == subset and t['gripper'] == gripper]
            groups[f'{subset}/{gripper}'] = counts(chosen)
        groups[subset] = counts(t for t in trials if t['subset'] == subset)
    for gripper in sorted({str(t['gripper']) for t in trials}):
        groups[gripper] = counts(t for t in trials if t['gripper'] == gripper)
    return {
        'reconciliation': RECONCILIATION,
        'source': str(directory),
        'total': counts(trials),
        'groups': groups,
        'notes': [
            'Empty closures are the trials criterion v2 labels invalid_placement: the '
            '05B tables listed them once as "invalid placements" and once as "empty '
            'closures"; they are the same 4 trials.',
            'The 05B figure "9 valid failures" is the number of bench failure verdicts '
            'on grasp trials of the criterion_validation subset (7 reference-valid '
            'failures and 2 invalid evaluations), as counted by the C08 failure latency '
            'and invalid-observation tallies. Reference-valid failures: 7 in all.',
            'The development subset has no reference-valid failure; its 2 bench '
            'failures are both invalid evaluations.',
        ],
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Print the reconciliation and write it beside the recorded files."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path, help='default: <directory>/reconciliation.json')
    args = parser.parse_args(argv)
    result = reconcile(args.directory)
    output = args.output or args.directory / 'reconciliation.json'
    output.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    total = result['total']
    assert isinstance(total, dict)
    for key in (
        'trials',
        'grasp_trials',
        'empty_closures',
        'valid_reference_successes',
        'valid_reference_failures',
        'invalid_evaluations',
        'TP',
        'TN',
        'FP_false_success',
        'FN_false_failure',
        'unknown_on_valid_success',
    ):
        print(f'{key}: {total[key]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

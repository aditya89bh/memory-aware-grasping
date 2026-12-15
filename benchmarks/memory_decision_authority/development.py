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
Analysis of the development experiment D06B (06B C07).

Reads what ``benchmarks/memory_aware_experiment/experiment.py`` wrote for
condition D06B and one gripper (development split, repetition 1; four
arms per scenario, paired) and runs nothing. The 05B analysis
(``analyse.py``) supplies retention, classifications with Wilson
intervals, the paired discordance tables and memory activation; this
adds, per arm, what 06B asks about effort authority:

- initial effort, target holding effort and actual final effort limit;
- effort adjustments and escalation (final above initial);
- physical failures (criterion v2 failure classes) apart from invalid
  evaluations; execution time; recovery requirements
  (``final_state: recovery_required``);
- memory: recommendation and fallback rates, and for each effort
  (initial, hold) whether memory or the baseline set it
  (``effort_authority``, memory-aware-execution-record/2).

Paired against the adaptive arm (same scenario, same order): how many
trials differ in initial effort, target hold or final effort, the mean
differences, and the retention of the trials in which memory changed an
effort. Every count is reported with its denominator; nothing is a claim
of improvement.

    python benchmarks/memory_decision_authority/development.py \
        results/memory_decision_authority/D06B/D06B/franka_hand \
        --output results/memory_decision_authority/D06B/franka_hand.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Mapping, Sequence
import importlib.util
import json
from pathlib import Path
import statistics
import sys
from types import ModuleType
from typing import Any

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
ANALYSIS = 'memory-decision-authority-development/1'
INVALID = 'invalid_evaluation'
RETAINED = 'retained'


def _analyse_module() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'memory_aware_experiment' / 'analyse.py'
    spec = importlib.util.spec_from_file_location('memory_experiment_analysis', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules.setdefault(spec.name, module)
    spec.loader.exec_module(module)
    return module


base = _analyse_module()


def _policy(trial: Mapping[str, Any]) -> Mapping[str, Any]:
    policy = trial['application']['policy']
    assert isinstance(policy, dict)
    return policy


def hold_effort(trial: Mapping[str, Any]) -> float | None:
    """Return the target holding effort: the hold rule's target, or the grasp effort."""
    policy = _policy(trial)
    if policy.get('kind') == 'conventional':  # one grasp effort, held unchanged
        return base.initial_effort(trial['application'])  # type: ignore[no-any-return]
    parameters = policy.get('initial_parameters')
    if isinstance(parameters, dict) and parameters.get('hold_effort') is not None:
        return float(parameters['hold_effort'])
    return None


def _row(trial: Mapping[str, Any]) -> dict[str, Any]:
    policy = _policy(trial)
    initial = base.initial_effort(trial['application'])
    final = base.grasp_effort(trial['application'])
    classification = str(trial['evaluation']['classification'])
    return {
        'initial': initial,
        'hold': hold_effort(trial),
        'final': final,
        'adjustments': int(policy.get('adjustment_count', 0)),
        'escalated': initial is not None and final is not None and final > initial + 1e-9,
        'classification': classification,
        'retained': classification == RETAINED,
        'physical_failure': classification not in (RETAINED, INVALID),
        'invalid': classification == INVALID,
        'duration_s': float(trial['application']['duration_s']),
        'recovery_required': policy.get('final_state') == 'recovery_required',
        'termination': str(policy.get('termination') or '-'),
    }


def _summary(values: Sequence[float]) -> dict[str, Any]:
    return base._summary([v for v in values if v is not None])  # type: ignore[no-any-return]


def arm_metrics(trials: Mapping[str, Mapping[str, Any]], ids: Sequence[str]) -> dict[str, Any]:
    """Return one arm's effort-authority metrics over the trials of ``ids`` that ran."""
    rows = [_row(trials[t]) for t in ids if t in trials]
    n = len(rows)
    report: dict[str, Any] = {
        'trials': n,
        'initial_effort': _summary([r['initial'] for r in rows]),
        'target_hold_effort': _summary([r['hold'] for r in rows]),
        'final_effort': _summary([r['final'] for r in rows]),
        'adjustments': sum(r['adjustments'] for r in rows),
        'trials_adjusted': sum(1 for r in rows if r['adjustments']),
        'adjustments_per_trial': Counter(r['adjustments'] for r in rows),
        'escalated': sum(1 for r in rows if r['escalated']),
        'retained': sum(1 for r in rows if r['retained']),
        'physical_failures': sum(1 for r in rows if r['physical_failure']),
        'invalid_evaluations': sum(1 for r in rows if r['invalid']),
        'classifications': dict(sorted(Counter(r['classification'] for r in rows).items())),
        'duration_s': {
            k: v
            for k, v in _summary([r['duration_s'] for r in rows]).items()
            if k != 'distribution'
        },
        'recovery_required': sum(1 for r in rows if r['recovery_required']),
        'terminations': dict(sorted(Counter(r['termination'] for r in rows).items())),
    }
    report['adjustments_per_trial'] = {
        str(k): v for k, v in sorted(report['adjustments_per_trial'].items())
    }
    authority = [_policy(trials[t]).get('effort_authority') for t in ids if t in trials]
    if any(isinstance(a, dict) for a in authority):
        report['effort_authority'] = {
            effort: dict(
                sorted(
                    Counter(
                        str(a.get(effort, {}).get('source'))
                        for a in authority
                        if isinstance(a, dict)
                    ).items()
                )
            )
            for effort in ('initial_effort', 'hold_effort')
        }
    return report


def _differs(first: float | None, second: float | None) -> bool:
    return first is None or second is None or abs(first - second) > 1e-9


def paired_with_adaptive(
    memory: Mapping[str, Mapping[str, Any]],
    adaptive: Mapping[str, Mapping[str, Any]],
    pairs: Sequence[str],
) -> dict[str, Any]:
    """Return the effort and outcome differences of memory_aware against adaptive."""
    changed: list[dict[str, Any]] = []
    deltas: dict[str, list[float]] = {'final': [], 'adjustments': [], 'duration_s': []}
    counts = Counter[str]()
    for trial in pairs:
        m, a = _row(memory[trial]), _row(adaptive[trial])
        for key in ('initial', 'hold', 'final'):
            counts[f'{key}_differs'] += _differs(m[key], a[key])
        if m['final'] is not None and a['final'] is not None:
            deltas['final'].append(m['final'] - a['final'])
        deltas['adjustments'].append(m['adjustments'] - a['adjustments'])
        deltas['duration_s'].append(m['duration_s'] - a['duration_s'])
        if _differs(m['initial'], a['initial']) or _differs(m['hold'], a['hold']):
            changed.append(
                {
                    'trial_id': trial,
                    'memory_aware': {k: m[k] for k in ('initial', 'hold', 'final', 'adjustments')}
                    | {'classification': m['classification']},
                    'adaptive': {k: a[k] for k in ('initial', 'hold', 'final', 'adjustments')}
                    | {'classification': a['classification']},
                }
            )

    def mean(values: list[float]) -> float | None:
        return statistics.fmean(values) if values else None

    return {
        'pairs': len(pairs),
        **{k: counts[k] for k in ('initial_differs', 'hold_differs', 'final_differs')},
        'mean_final_effort_difference': mean(deltas['final']),
        'mean_adjustment_difference': mean(deltas['adjustments']),
        'mean_duration_difference_s': mean(deltas['duration_s']),
        'median_duration_difference_s': (
            statistics.median(deltas['duration_s']) if deltas['duration_s'] else None
        ),
        'memory_changed_an_effort': len(changed),
        'changed_trials': changed,
        'retention_where_memory_changed_an_effort': {
            'memory_aware': sum(c['memory_aware']['classification'] == RETAINED for c in changed),
            'adaptive': sum(c['adaptive']['classification'] == RETAINED for c in changed),
            'pairs': len(changed),
        },
    }


def against_previous(previous: Path, current: Path) -> dict[str, Any]:
    """
    Return how the revised memory-aware arm differs from a previous one.

    ``previous`` and ``current`` are memory_aware arm directories (for
    example 06A E1 and D06B); only the trials both ran (same scenario id)
    are compared. Descriptive: the runs are separate executions.
    """
    old, new = base.load_policy(previous), base.load_policy(current)
    shared = sorted(set(old) & set(new))
    changed = []
    for trial in shared:
        before, after = _row(old[trial]), _row(new[trial])
        if _differs(before['initial'], after['initial']) or _differs(
            before['hold'], after['hold']
        ):
            changed.append(
                {
                    'trial_id': trial,
                    'previous': {k: before[k] for k in ('initial', 'hold', 'classification')},
                    'revised': {k: after[k] for k in ('initial', 'hold', 'classification')},
                }
            )
    return {
        'previous': str(previous),
        'revised': str(current),
        'shared_trials': len(shared),
        'memory_used': {
            'previous': sum(base.memory_use(old[t])[0] for t in shared),
            'revised': sum(base.memory_use(new[t])[0] for t in shared),
        },
        'retained': {
            'previous': sum(_row(old[t])['retained'] for t in shared),
            'revised': sum(_row(new[t])['retained'] for t in shared),
        },
        'effort_differs': len(changed),
        'changed_trials': changed,
    }


def analyse(directory: Path) -> dict[str, Any]:
    """Return the D06B analysis of one gripper."""
    report: dict[str, Any] = base.analyse(directory)
    experiment = json.loads((directory / 'experiment.json').read_text(encoding='utf-8'))
    planned = [str(t) for g in experiment['groups'] for t in g['pairs']]
    ids = [f'v2-{t.split("/", 1)[1].replace("/", "-")}' for t in planned]
    arms = {p: base.load_policy(directory / p) for p in base.POLICY_ORDER}
    complete = [t for t in ids if all(t in arms[p] for p in base.POLICY_ORDER)]
    return {
        'analysis': ANALYSIS,
        'base_analysis': report['analysis'],
        'condition': experiment['condition'],
        'gripper': experiment['gripper'],
        'memory_config': experiment.get('memory_config'),
        'eligibility_policy': experiment.get('eligibility_policy'),
        'experiment_manifest': experiment.get('experiment_manifest'),
        'planned_pairs': len(ids),
        'complete_pairs': len(complete),
        'effort_authority': {p: arm_metrics(arms[p], ids) for p in base.POLICY_ORDER},
        'memory_vs_adaptive': paired_with_adaptive(
            arms['memory_aware'], arms['adaptive'], complete
        ),
        'base': report,
    }


def markdown(report: Mapping[str, Any]) -> str:
    """Return the per-arm table of one gripper."""
    lines = [
        f'### {report["gripper"]} ({report["complete_pairs"]}/{report["planned_pairs"]} '
        'complete pairs)',
        '',
        '| Arm | Initial (mean) | Target hold (mean) | Final (mean) | Adjustments '
        '| Escalated | Retained | Physical failures | Invalid | Duration median s '
        '| Recovery required |',
        '|---|---|---|---|---|---|---|---|---|---|---|',
    ]

    def f(summary: Mapping[str, Any]) -> str:
        return f'{summary["mean"]:.3g}' if summary.get('n') else '-'

    for arm, m in report['effort_authority'].items():
        lines.append(
            f'| {arm} | {f(m["initial_effort"])} | {f(m["target_hold_effort"])} '
            f'| {f(m["final_effort"])} | {m["adjustments"]} | {m["escalated"]}/{m["trials"]} '
            f'| {m["retained"]}/{m["trials"]} | {m["physical_failures"]} '
            f'| {m["invalid_evaluations"]} | {m["duration_s"].get("median", 0):.2f} '
            f'| {m["recovery_required"]} |'
        )
    memory = report['base']['policies']['memory_aware'].get('memory', {})
    paired = report['memory_vs_adaptive']
    lines += [
        '',
        f'Memory: {memory.get("activated")} recommendations, {memory.get("fallbacks")} '
        f'fallbacks; reasons {memory.get("fallback_reasons")}.',
        f'Against adaptive ({paired["pairs"]} pairs): initial differs in '
        f'{paired["initial_differs"]}, target hold in {paired["hold_differs"]}, final effort '
        f'in {paired["final_differs"]}.',
    ]
    return '\n'.join(lines) + '\n'


def main(argv: Sequence[str] | None = None) -> int:
    """Analyse D06B for one gripper."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--previous', type=Path, default=None, help='a previous memory_aware arm to compare with'
    )
    args = parser.parse_args(argv)
    report = analyse(args.directory)
    if args.previous is not None:
        report['against_previous'] = against_previous(
            args.previous, args.directory / 'memory_aware'
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, default=str) + '\n', encoding='utf-8')
    args.output.with_suffix('.md').write_text(markdown(report), encoding='utf-8')
    print(markdown(report))
    return 0


if __name__ == '__main__':
    sys.exit(main())

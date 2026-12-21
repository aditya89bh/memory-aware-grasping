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
Analysis of the paired development evaluation D06C (06B step 3).

Reads what ``benchmarks/memory_aware_experiment/experiment.py`` wrote for
condition D06C and one gripper (development split, repetition 1; five
arms per scenario, paired; every adaptive arm on controller 1.1.0) and
runs nothing. The metrics were declared before the run:

- **retention** per arm, with Wilson 95 % intervals; physical failures
  and invalid evaluations apart;
- **applied holding effort**: the final effort limit the trial ran
  (mean over all trials and over retained trials);
- **unnecessary holding effort**: for each scenario, h* is the lowest
  final effort among the two fixed-hold references (``adaptive``,
  ``adaptive_reduced_hold``) that retained the object in this
  evaluation; for each retained trial of an arm, max(0, final - h*).
  Scenarios that neither reference retained have no h* and are counted
  apart. h* is only as low as the reduced hold: it cannot see a lower
  sufficient effort;
- **memory recommendation acceptance**: per effort, how often memory
  recommended (and changed the baseline) or abstained, with the
  abstention reasons; and how often the controller executed what memory
  recommended (``effort_authority``) or refused it;
- **decision changes attributable to memory**: paired against
  ``adaptive`` (the same controller and configuration without memory)
  and against ``adaptive_reduced_hold``: the trials where memory's
  executed initial effort or hold differs, and their outcome change
  table (retained in both, gained, lost, neither);
- **safety regressions**: pairs the reference retained and memory did
  not; recovery required; adjustment refusals and unanswered
  adjustments (every code other than ``applied``); application errors.

Every count is reported with its denominator. Nothing here is a claim of
improvement; D06C is a development evaluation on the contexts the
histories were collected on.

``post_hoc`` (added after the run, descriptive, not a declared metric):
the outcomes split by memory's hold decision (lowered, kept at the
baseline, abstained) against both references, and the noise floor: in
pairs of fixed arms that executed the same initial and final effort, how
often the outcome still differed.

    python benchmarks/memory_decision_authority/development_06c.py \
        results/memory_decision_authority/D06C/D06C/franka_hand \
        --output results/memory_decision_authority/D06C/franka_hand.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Mapping, Sequence
import json
from pathlib import Path
import sys
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import development  # noqa: E402

ANALYSIS = 'memory-decision-authority-d06c/1'
ARMS = (
    'conventional',
    'adaptive',
    'adaptive_reduced_hold',
    'adaptive_matched_fixed',
    'memory_aware',
)
REFERENCES = ('adaptive', 'adaptive_reduced_hold')
base = development.base
Trials = Mapping[str, Mapping[str, Any]]


def _row(trial: Mapping[str, Any]) -> dict[str, Any]:
    row = development._row(trial)
    policy = development._policy(trial)
    codes = Counter(
        str(a.get('code')) for a in policy.get('adjustments') or () if isinstance(a, dict)
    )
    row['adjustment_codes'] = dict(codes)
    row['errors'] = len(trial['application'].get('errors') or ())
    return row


def h_star(arms: Mapping[str, Trials], trial: str) -> float | None:
    """Return the lowest final effort of a fixed-hold reference that retained ``trial``."""
    efforts = [
        _row(arms[r][trial])['final']
        for r in REFERENCES
        if trial in arms[r] and _row(arms[r][trial])['retained']
    ]
    efforts = [e for e in efforts if e is not None]
    return min(efforts) if efforts else None


def arm_report(arms: Mapping[str, Trials], arm: str, ids: Sequence[str]) -> dict[str, Any]:
    """Return one arm's declared metrics over the trials of ``ids`` it ran."""
    trials = arms[arm]
    rows = {t: _row(trials[t]) for t in ids if t in trials}
    n = len(rows)
    retained = [t for t, r in rows.items() if r['retained']]
    finals = [r['final'] for r in rows.values() if r['final'] is not None]
    excess: list[float] = []
    no_reference = 0
    for t in retained:
        star = h_star(arms, t)
        if star is None:
            no_reference += 1
        elif rows[t]['final'] is not None:
            excess.append(max(0.0, rows[t]['final'] - star))
    codes: Counter[str] = Counter()
    for r in rows.values():
        codes.update(r['adjustment_codes'])
    interval = base.wilson(len(retained), n) if n else None
    return {
        'trials': n,
        'retained': len(retained),
        'retention': len(retained) / n if n else None,
        'retention_wilson95': interval,
        'physical_failures': sum(r['physical_failure'] for r in rows.values()),
        'invalid_evaluations': sum(r['invalid'] for r in rows.values()),
        'classifications': dict(
            sorted(Counter(r['classification'] for r in rows.values()).items())
        ),
        'applied_hold_effort': development._summary(finals),
        'applied_hold_effort_retained': development._summary(
            [rows[t]['final'] for t in retained if rows[t]['final'] is not None]
        ),
        'initial_effort': development._summary([r['initial'] for r in rows.values()]),
        'unnecessary_hold': {
            'retained_trials_with_reference': len(excess),
            'retained_trials_without_reference': no_reference,
            'mean': sum(excess) / len(excess) if excess else None,
            'total': sum(excess),
            'trials_above_reference': sum(1 for e in excess if e > 1e-9),
        },
        'adjustments': sum(r['adjustments'] for r in rows.values()),
        'adjustment_codes': dict(sorted(codes.items())),
        'refused_or_unanswered_adjustments': sum(v for k, v in codes.items() if k != 'applied'),
        'recovery_required': sum(r['recovery_required'] for r in rows.values()),
        'application_errors': sum(r['errors'] for r in rows.values()),
        'terminations': dict(sorted(Counter(r['termination'] for r in rows.values()).items())),
    }


def acceptance(trials: Trials, ids: Sequence[str]) -> dict[str, Any]:
    """Return how often memory recommended, abstained, and was executed, per effort."""
    hold: Counter[str] = Counter()
    hold_reasons: Counter[str] = Counter()
    initial: Counter[str] = Counter()
    initial_reasons: Counter[str] = Counter()
    executed: dict[str, Counter[str]] = {'initial_effort': Counter(), 'hold_effort': Counter()}
    refused = 0
    n = 0
    for t in ids:
        if t not in trials:
            continue
        n += 1
        policy = development._policy(trials[t])
        decision = policy.get('memory_decision') or {}
        if decision.get('fallback'):
            refused += str(decision['fallback']).startswith('recommended tuple refused')
            decision = decision.get('decision') or {}
        record = decision.get('hold')
        if isinstance(record, dict):
            status = str(record.get('status'))
            if status == 'recommended':
                status += (
                    ' (changes baseline)' if record.get('changes_baseline') else ' (= baseline)'
                )
            else:
                hold_reasons[str((record.get('reasons') or ['-'])[0]).split(';')[0]] += 1
            hold[status] += 1
        else:
            hold['no hold decision'] += 1
        # With a hold decision the record's source is the merged advice's.
        source = str(decision.get('initial_decision_source', decision.get('source', '-')))
        initial[source] += 1
        if source != 'memory':
            initial_reasons[str((decision.get('reasons') or ['-'])[0]).split(':')[0]] += 1
        authority = policy.get('effort_authority') or {}
        for effort in executed:
            executed[effort][str((authority.get(effort) or {}).get('source', '-'))] += 1
    return {
        'trials': n,
        'hold_decision': dict(sorted(hold.items())),
        'hold_abstention_reasons': dict(sorted(hold_reasons.items())),
        'initial_decision_source': dict(sorted(initial.items())),
        'initial_fallback_reasons': dict(sorted(initial_reasons.items())),
        'executed_source': {k: dict(sorted(v.items())) for k, v in executed.items()},
        'recommendations_refused_by_controller': refused,
    }


def changes(memory: Trials, reference: Trials, pairs: Sequence[str]) -> dict[str, Any]:
    """Return the memory arm's decision changes against ``reference`` and their outcomes."""
    table: Counter[str] = Counter()
    changed = []
    for t in pairs:
        m, r = _row(memory[t]), _row(reference[t])
        if not (
            development._differs(m['initial'], r['initial'])
            or development._differs(m['final'], r['final'])
        ):
            continue
        key = {
            (True, True): 'retained_both',
            (True, False): 'memory_only',
            (False, True): 'reference_only',
            (False, False): 'neither',
        }[(m['retained'], r['retained'])]
        table[key] += 1
        changed.append(
            {
                'trial_id': t,
                'memory_aware': {k: m[k] for k in ('initial', 'final', 'classification')},
                'reference': {k: r[k] for k in ('initial', 'final', 'classification')},
            }
        )
    lost = [t for t in pairs if _row(reference[t])['retained'] and not _row(memory[t])['retained']]
    gained = [
        t for t in pairs if _row(memory[t])['retained'] and not _row(reference[t])['retained']
    ]
    return {
        'pairs': len(pairs),
        'decision_changes': len(changed),
        'outcomes_where_changed': {
            k: table[k] for k in ('retained_both', 'memory_only', 'reference_only', 'neither')
        },
        'safety_regressions': {'reference_retained_memory_not': lost},
        'memory_retained_reference_not': gained,
        'sign_test_p': base.sign_test(len(gained), len(lost)),
        'changed_trials': changed,
    }


def _hold_status(trial: Mapping[str, Any]) -> str:
    decision = development._policy(trial).get('memory_decision') or {}
    if decision.get('fallback'):
        decision = decision.get('decision') or {}
    hold = decision.get('hold')
    if not isinstance(hold, dict):
        return 'no hold decision'
    if hold.get('status') != 'recommended':
        return 'abstained'
    return 'changed the baseline' if hold.get('changes_baseline') else 'kept the baseline'


def post_hoc(arms: Mapping[str, Trials], pairs: Sequence[str]) -> dict[str, Any]:
    """Return the descriptive, after-the-run breakdowns (not declared metrics)."""
    by_decision: dict[str, dict[str, Any]] = {}
    for t in pairs:
        status = _hold_status(arms['memory_aware'][t])
        entry = by_decision.setdefault(
            status,
            {'trials': 0, 'memory_retained': 0, 'final_effort': Counter()}
            | {f'{r}_retained': 0 for r in REFERENCES},
        )
        m = _row(arms['memory_aware'][t])
        entry['trials'] += 1
        entry['memory_retained'] += m['retained']
        entry['final_effort'][f'{m["final"]:g}' if m['final'] is not None else '-'] += 1
        for r in REFERENCES:
            entry[f'{r}_retained'] += _row(arms[r][t])['retained']
    for entry in by_decision.values():
        entry['final_effort'] = dict(sorted(entry['final_effort'].items()))
    noise: dict[str, dict[str, int]] = {}
    for first, second in (
        ('memory_aware', 'adaptive'),
        ('memory_aware', 'adaptive_reduced_hold'),
        ('adaptive', 'adaptive_matched_fixed'),
    ):
        same = discordant = 0
        for t in pairs:
            a, b = _row(arms[first][t]), _row(arms[second][t])
            if development._differs(a['initial'], b['initial']) or development._differs(
                a['final'], b['final']
            ):
                continue
            same += 1
            discordant += a['retained'] != b['retained']
        noise[f'{first} vs {second}'] = {'same_efforts': same, 'outcome_differs': discordant}
    return {'by_hold_decision': by_decision, 'identical_effort_discordance': noise}


def analyse(directory: Path) -> dict[str, Any]:
    """Return the D06C analysis of one gripper."""
    experiment = json.loads((directory / 'experiment.json').read_text(encoding='utf-8'))
    if experiment.get('condition') != 'D06C':
        raise SystemExit(f'{directory} is not a D06C run')
    planned = [str(t) for g in experiment['groups'] for t in g['pairs']]
    ids = [f'v2-{t.split("/", 1)[1].replace("/", "-")}' for t in planned]
    arms = {a: base.load_policy(directory / a) for a in ARMS}
    complete = [t for t in ids if all(t in arms[a] for a in ARMS)]
    missing = {t: [a for a in ARMS if t not in arms[a]] for t in ids if t not in complete}
    return {
        'analysis': ANALYSIS,
        'condition': 'D06C',
        'gripper': experiment['gripper'],
        'adaptive_configs': experiment.get('adaptive_configs'),
        'memory_config': experiment.get('memory_config'),
        'eligibility_policy': experiment.get('eligibility_policy'),
        'hold_histories': experiment.get('hold_histories'),
        'experiment_manifest': experiment.get('experiment_manifest'),
        'matched_choice': experiment.get('matched_choice'),
        'planned_pairs': len(ids),
        'complete_pairs': len(complete),
        'incomplete_pairs': missing,
        'arms': {a: arm_report(arms, a, complete) for a in ARMS},
        'memory_acceptance': acceptance(arms['memory_aware'], complete),
        'memory_vs_adaptive': changes(arms['memory_aware'], arms['adaptive'], complete),
        'memory_vs_reduced_hold': changes(
            arms['memory_aware'], arms['adaptive_reduced_hold'], complete
        ),
        'reduced_hold_vs_adaptive': changes(
            arms['adaptive_reduced_hold'], arms['adaptive'], complete
        ),
        'post_hoc': post_hoc(arms, complete),
    }


def markdown(report: Mapping[str, Any]) -> str:
    """Return the per-arm table and the paired summaries of one gripper."""
    lines = [
        f'### {report["gripper"]} ({report["complete_pairs"]}/{report["planned_pairs"]} '
        'complete pairs)',
        '',
        '| Arm | Retained | Wilson 95 % | Physical failures | Invalid | Applied hold (mean) '
        '| Unnecessary hold (mean, n) | Not applied adjustments | Recovery required |',
        '|---|---|---|---|---|---|---|---|---|',
    ]
    for arm, m in report['arms'].items():
        ci = m['retention_wilson95']
        hold = m['applied_hold_effort']
        excess = m['unnecessary_hold']
        interval = '-' if ci is None else f'{ci[0]:.2f}-{ci[1]:.2f}'
        applied = f'{hold["mean"]:.3g}' if hold.get('n') else '-'
        mean = '-' if excess['mean'] is None else f'{excess["mean"]:.3g}'
        lines.append(
            f'| {arm} | {m["retained"]}/{m["trials"]} | {interval} '
            f'| {m["physical_failures"]} | {m["invalid_evaluations"]} | {applied} '
            f'| {mean}, {excess["retained_trials_with_reference"]} '
            f'| {m["refused_or_unanswered_adjustments"]} | {m["recovery_required"]} |'
        )
    accepted = report['memory_acceptance']
    lines += [
        '',
        f'Memory hold decisions: {accepted["hold_decision"]}; abstentions: '
        f'{accepted["hold_abstention_reasons"]}.',
        f'Initial-effort decisions: {accepted["initial_decision_source"]}; executed '
        f'sources: {accepted["executed_source"]}; refused by the controller: '
        f'{accepted["recommendations_refused_by_controller"]}.',
    ]
    for key, name in (
        ('memory_vs_adaptive', 'adaptive'),
        ('memory_vs_reduced_hold', 'reduced hold'),
        ('reduced_hold_vs_adaptive', 'reduced hold vs adaptive'),
    ):
        c = report[key]
        lines.append(
            f'Against {name} ({c["pairs"]} pairs): {c["decision_changes"]} decision changes, '
            f'outcomes {c["outcomes_where_changed"]}; reference retained but not this arm: '
            f'{len(c["safety_regressions"]["reference_retained_memory_not"])}; the reverse: '
            f'{len(c["memory_retained_reference_not"])}.'
        )
    return '\n'.join(lines) + '\n'


def main(argv: Sequence[str] | None = None) -> int:
    """Analyse D06C for one gripper."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    report = analyse(args.directory)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, default=str) + '\n', encoding='utf-8')
    args.output.with_suffix('.md').write_text(markdown(report), encoding='utf-8')
    print(markdown(report))
    return 0


if __name__ == '__main__':
    sys.exit(main())

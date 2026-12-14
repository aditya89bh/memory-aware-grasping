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
Analysis of the paired memory-aware experiment (05B C17).

Reads the files ``experiment.py`` wrote for one condition and gripper
(``<output>/<condition>/<gripper>/<policy>/<object>/``); runs nothing.
Criterion v2 labels are read here, offline, and never reach a policy.

Per policy, always with its denominator (the planned pairs, not only the
trials that ran): retention and every other classification with a Wilson
95 % interval, invalid evaluations, execution failures, duration, initial
and final (grasp) effort, load displacement, corrective actions (effort
adjustments), terminations. Memory-aware only: activation and fallback
rates, the fallback reasons and the recommended initial efforts.

Paired: discordant counts (retained by one policy only) for memory_aware
against each other policy and for adaptive against
adaptive_matched_fixed, with an exact two-sided sign-test p-value
reported **descriptively**; the incomplete pairs, listed; results
conditional on memory activation next to the all-trial results, never
alone. Nothing here is a claim of improvement: the counts are small and
the run is preliminary (protocol section 7).

    python benchmarks/memory_aware_experiment/analyse.py \
        results/memory_aware_experiment/E1/franka_hand --output analysis.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
import importlib.util
import json
import math
from pathlib import Path
import statistics
import sys
from types import ModuleType

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
ANALYSIS = 'memory-aware-experiment-analysis/1'
POLICY_ORDER = ('conventional', 'adaptive', 'adaptive_matched_fixed', 'memory_aware')
COMPARISONS = (
    ('memory_aware', 'conventional'),
    ('memory_aware', 'adaptive'),
    ('memory_aware', 'adaptive_matched_fixed'),
    ('adaptive', 'adaptive_matched_fixed'),
)
RETAINED = 'retained'
Z95 = 1.959963984540054


def _compare_module() -> ModuleType:
    path = REPOSITORY / 'benchmarks' / 'adaptive_grasping' / 'compare_policies.py'
    spec = importlib.util.spec_from_file_location('compare_policies', path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


compare = _compare_module()


def wilson(successes: int, trials: int) -> tuple[float, float] | None:
    """Return the Wilson 95 % interval of a proportion (None without trials)."""
    if trials == 0:
        return None
    p = successes / trials
    denominator = 1.0 + Z95**2 / trials
    centre = (p + Z95**2 / (2 * trials)) / denominator
    half = Z95 * math.sqrt(p * (1 - p) / trials + Z95**2 / (4 * trials**2)) / denominator
    return (max(0.0, centre - half), min(1.0, centre + half))


def sign_test(first_only: int, second_only: int) -> float | None:
    """Return the exact two-sided binomial p-value of discordant pairs (descriptive)."""
    n = first_only + second_only
    if n == 0:
        return None
    k = min(first_only, second_only)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / math.pow(2.0, n)
    return min(1.0, 2.0 * tail)


def load_policy(directory: Path) -> dict[str, dict[str, object]]:
    """Return one policy's trials (application, evaluation, load) over its object folders."""
    trials: dict[str, dict[str, object]] = {}
    if not directory.exists():
        return trials
    for group in sorted(p for p in directory.iterdir() if p.is_dir()):
        decisions = {
            str(r.get('trial_id')): r for r in compare._lines(group / 'memory_decisions.jsonl')
        }
        for trial_id, trial in compare.load_run(group).items():
            trials[trial_id] = {**trial, 'decision': decisions.get(trial_id)}
    return trials


def _policy(application: Mapping[str, object]) -> Mapping[str, object]:
    policy = application['policy']
    assert isinstance(policy, dict)
    return policy


def initial_effort(application: Mapping[str, object]) -> float | None:
    """Return the trial's initial (contact) effort limit."""
    policy = _policy(application)
    if policy.get('initial_effort') is not None:
        return float(str(policy['initial_effort']))
    commands = application.get('commands')
    for command in commands if isinstance(commands, list) else []:
        if command.get('operation') == 'grasp':
            return float(command['resolved']['effort']['value'])
    return None


def grasp_effort(application: Mapping[str, object]) -> float | None:
    """Return the effort limit the grasp ended with (adaptive and memory-aware alike)."""
    policy = _policy(application)
    if policy.get('kind') in ('adaptive', 'memory_aware'):
        adaptive = {**application, 'policy': {**policy, 'kind': 'adaptive'}}
        return compare._grasp_effort(adaptive)  # type: ignore[no-any-return]
    return compare._grasp_effort(application)  # type: ignore[no-any-return]


def memory_use(trial: Mapping[str, object]) -> tuple[bool, str]:
    """Return whether memory set the initial parameters, and the fallback reason if not."""
    application = trial['application']
    assert isinstance(application, dict)
    policy = _policy(application)
    selection = policy.get('parameter_selection')
    source = selection.get('source') if isinstance(selection, dict) else None
    if source == 'memory':
        return True, ''
    decision = policy.get('memory_decision')
    if not isinstance(decision, dict):
        return False, 'no decision recorded'
    if decision.get('fallback'):
        return False, str(decision['fallback']).split(':')[0]
    reasons = decision.get('reasons')
    if isinstance(reasons, list) and reasons:
        return False, str(reasons[0]).split(':')[0]
    return False, 'baseline (no reason recorded)'


def _summary(values: Sequence[float]) -> dict[str, object]:
    if not values:
        return {'n': 0}
    return {
        'n': len(values),
        'mean': statistics.fmean(values),
        'median': statistics.median(values),
        'min': min(values),
        'max': max(values),
        'distribution': dict(sorted(Counter(f'{v:g}' for v in values).items())),
    }


def policy_metrics(
    trials: Mapping[str, Mapping[str, object]], planned: Sequence[str]
) -> dict[str, object]:
    """Return one policy's metrics; rates use the planned pairs as denominator."""
    ran = [t for t in planned if t in trials]
    base: dict[str, object] = compare.metrics({t: trials[t] for t in ran})
    classes = base['classifications']
    assert isinstance(classes, dict)
    denominator = len(planned)
    retained = int(classes.get(RETAINED, 0))
    initial = [e for t in ran if (e := initial_effort(trials[t]['application'])) is not None]  # type: ignore[arg-type]
    final = [e for t in ran if (e := grasp_effort(trials[t]['application'])) is not None]  # type: ignore[arg-type]
    report: dict[str, object] = {
        **base,
        'planned': denominator,
        'missing': sorted(set(planned) - set(trials)),
        'retained_of_planned': retained,
        'retention_rate_of_planned': retained / denominator if denominator else None,
        'retention_wilson95_of_planned': wilson(retained, denominator),
        'classifications_of_planned': {
            **{k: int(v) for k, v in classes.items()},
            'not_run': denominator - len(ran),
        },
        'initial_effort': _summary(initial),
        'grasp_effort': _summary(final),
    }
    if any(_policy(trials[t]['application']).get('kind') == 'memory_aware' for t in ran):  # type: ignore[arg-type]
        uses = [memory_use(trials[t]) for t in ran]
        active = sum(1 for used, _ in uses if used)
        report['memory'] = {
            'activated': active,
            'activation_rate': active / len(ran) if ran else None,
            'fallbacks': len(ran) - active,
            'fallback_rate': (len(ran) - active) / len(ran) if ran else None,
            'fallback_reasons': dict(sorted(Counter(r for used, r in uses if not used).items())),
            'recommended_initial_effort': _summary(
                [
                    e
                    for t, (used, _) in zip(ran, uses, strict=True)
                    if used and (e := initial_effort(trials[t]['application'])) is not None  # type: ignore[arg-type]
                ]
            ),
            'decisions_logged': sum(1 for t in ran if trials[t].get('decision') is not None),
        }
    return report


def _retained(trial: Mapping[str, object]) -> bool:
    evaluation = trial['evaluation']
    assert isinstance(evaluation, dict)
    return evaluation.get('classification') == RETAINED


def discordance(
    first: Mapping[str, Mapping[str, object]],
    second: Mapping[str, Mapping[str, object]],
    pairs: Iterable[str],
) -> dict[str, object]:
    """Return the paired retention table of two policies over complete pairs."""
    table: Counter[str] = Counter()
    for trial in pairs:
        table[f'{int(_retained(first[trial]))}{int(_retained(second[trial]))}'] += 1
    first_only, second_only = table['10'], table['01']
    return {
        'pairs': sum(table.values()),
        'both_retained': table['11'],
        'neither_retained': table['00'],
        'first_only': first_only,
        'second_only': second_only,
        'sign_test_p_descriptive': sign_test(first_only, second_only),
    }


def analyse(directory: Path) -> dict[str, object]:
    """Return the analysis of one condition and gripper."""
    experiment = json.loads((directory / 'experiment.json').read_text(encoding='utf-8'))
    planned = [str(t) for g in experiment['groups'] for t in g['pairs']]
    ids = [f'v2-{t.split("/", 1)[1].replace("/", "-")}' for t in planned]
    policies = {p: load_policy(directory / p) for p in POLICY_ORDER}
    complete = [t for t in ids if all(t in policies[p] for p in POLICY_ORDER)]
    incomplete = {
        t: sorted(p for p in POLICY_ORDER if t not in policies[p])
        for t in ids
        if t not in complete
    }
    report: dict[str, object] = {
        'analysis': ANALYSIS,
        'condition': experiment['condition'],
        'gripper': experiment['gripper'],
        'pipeline_check': experiment.get('pipeline_check', False),
        'note': experiment.get('note', ''),
        'history_sha256': experiment['history']['sha256'],
        'matched_choice': experiment['matched_choice'],
        'planned_pairs': len(ids),
        'complete_pairs': len(complete),
        'incomplete_pairs': incomplete,
        'policies': {p: policy_metrics(policies[p], ids) for p in POLICY_ORDER},
        'paired': {
            f'{a}_vs_{b}': discordance(policies[a], policies[b], complete) for a, b in COMPARISONS
        },
    }
    memory = policies['memory_aware']
    activated = [t for t in complete if memory_use(memory[t])[0]]
    report['conditional_on_activation'] = {
        'descriptive_only': True,
        'pairs': len(activated),
        'paired': {
            f'{a}_vs_{b}': discordance(policies[a], policies[b], activated)
            for a, b in COMPARISONS
            if a == 'memory_aware'
        },
    }
    return report


def main(argv: Sequence[str] | None = None) -> int:
    """Analyse one condition and gripper."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args(argv)
    report = analyse(args.directory)
    output = args.output or args.directory / 'analysis.json'
    output.write_text(json.dumps(report, indent=2, default=str) + '\n', encoding='utf-8')
    print(f'{report["complete_pairs"]}/{report["planned_pairs"]} complete pairs -> {output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

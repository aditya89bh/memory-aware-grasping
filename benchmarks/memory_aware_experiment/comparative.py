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
Comparative evaluation of the four policies (06A).

Extends ``analyse.py`` (05B C17) and runs nothing: it reads the files
``experiment.py`` wrote for one condition (``<condition>/<gripper>/...``)
and, for the origin and sensitivity sections only, the labelling record of
each frozen history (``labelling.jsonl``, written when the history was
labelled in 05F). Criterion v2 labels are read offline and never reach a
policy.

Per gripper, over the planned pairs:

* retention with a Wilson 95 % interval, physical non-retention, invalid
  evaluations and execution failures kept apart;
* paired retention differences for every pair of policies, with a
  Newcombe (1998, method 10) 95 % interval and a descriptive sign test;
* paired differences of grasp effort and duration (normal-approximation
  95 % interval, descriptive);
* memory recommendation and fallback rates, and the actual change of the
  initial effort against the frozen baseline;
* retention by object category and by object;
* the discordant pairs, where memory_aware is retained and another policy
  is not (improves) or the reverse (worsens);
* the origin of every effort change: comparable failure evidence,
  missing or invalid history trials, or the distribution of successes;
* a descriptive sensitivity of the matched comparator's historical
  selection to the treatment of invalid and missing trials. The comparator
  is not changed and nothing is rerun with another value.

    H=results/experience_collection/sim_supervised_v1
    python benchmarks/memory_aware_experiment/comparative.py \
        results/memory_aware_experiment/E1/E1 \
        --labelling franka_hand=$H/franka_hand/labelling.jsonl \
        --labelling robotiq_2f85=$H/robotiq_2f85/labelling.jsonl \
        --output results/memory_aware_experiment/E1/comparative.json
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from collections.abc import Iterable, Mapping, Sequence
import importlib.util
import itertools
import json
import math
from pathlib import Path
import statistics
import sys
from types import ModuleType
from typing import Any

HERE = Path(__file__).resolve().parent
COMPARATIVE = 'memory-aware-comparative-evaluation/1'
INVALID = 'invalid_evaluation'
EPSILON = 1e-9
# Origin classes of a memory-aware effort that differs from the baseline.
FAILURE_EVIDENCE = 'comparable_failure_evidence'
INCOMPLETE = 'missing_or_invalid_history_trials'
SUCCESSES = 'distribution_of_successes'


def _analyse() -> ModuleType:
    spec = importlib.util.spec_from_file_location(
        'memory_experiment_analysis', HERE / 'analyse.py'
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


analyse = _analyse()
POLICY_ORDER: tuple[str, ...] = analyse.POLICY_ORDER
PAIRS = tuple(itertools.combinations(POLICY_ORDER, 2))


# --- statistics -------------------------------------------------------------


def paired_difference(
    both: int, first_only: int, second_only: int, neither: int
) -> dict[str, Any]:
    """Return p1 - p2 of two paired proportions with Newcombe's method-10 95 % interval."""
    n = both + first_only + second_only + neither
    if n == 0:
        return {'n': 0, 'difference': None, 'ci95': None}
    first, second = both + first_only, both + second_only
    p1, p2 = first / n, second / n
    l1, u1 = analyse.wilson(first, n)
    l2, u2 = analyse.wilson(second, n)
    product = first * (n - first) * second * (n - second)
    phi = 0.0 if product == 0 else (both * neither - first_only * second_only) / math.sqrt(product)
    difference = p1 - p2
    lower = (p1 - l1) ** 2 - 2 * phi * (p1 - l1) * (u2 - p2) + (u2 - p2) ** 2
    upper = (u1 - p1) ** 2 - 2 * phi * (u1 - p1) * (p2 - l2) + (p2 - l2) ** 2
    return {
        'n': n,
        'difference': difference,
        'ci95': (
            max(-1.0, difference - math.sqrt(max(lower, 0.0))),
            min(1.0, difference + math.sqrt(max(upper, 0.0))),
        ),
        'method': 'Newcombe (1998) method 10, paired',
    }


def mean_difference(values: Sequence[float]) -> dict[str, Any]:
    """Return the mean of paired differences with a normal-approximation 95 % interval."""
    if not values:
        return {'n': 0, 'mean': None, 'ci95': None}
    mean = statistics.fmean(values)
    if len(values) < 2:
        return {'n': 1, 'mean': mean, 'ci95': None}
    half = analyse.Z95 * statistics.stdev(values) / math.sqrt(len(values))
    return {
        'n': len(values),
        'mean': mean,
        'ci95': (mean - half, mean + half),
        'nonzero': sum(1 for v in values if abs(v) > EPSILON),
        'method': 'normal approximation, descriptive',
    }


# --- trial helpers ------------------------------------------------------------


def trial_parts(trial_id: str) -> tuple[str, int, str]:
    """Return (object, repetition, load) of ``v2-<gripper>-<object>-r<n>-<load>[-e<x>]``."""
    parts = trial_id.split('-')
    return parts[2], int(parts[3][1:]), parts[4]


def classification(trial: Mapping[str, Any]) -> str:
    """Return a trial's criterion v2 classification."""
    evaluation = trial['evaluation']
    assert isinstance(evaluation, dict)
    return str(evaluation['classification'])


def retained(trial: Mapping[str, Any]) -> bool:
    """Return whether criterion v2 classified the trial as retained."""
    return classification(trial) == str(analyse.RETAINED)


def baseline_effort(decision: Mapping[str, Any] | None) -> float | None:
    """Return the frozen baseline initial effort a memory decision compared against."""
    if not isinstance(decision, dict):
        return None
    baseline = decision.get('baseline')
    if not isinstance(baseline, dict):
        return None
    return float(baseline['parameters']['initial_effort'])


def decision_category(decision: Mapping[str, Any] | None) -> str:
    """Return the declared object category of a memory decision ('unknown' if absent)."""
    if not isinstance(decision, dict):
        return 'unknown'
    try:
        value = decision['query']['object_context']['category']['value']
    except (KeyError, TypeError):
        value = (decision.get('baseline') or {}).get('category')
    return str(value) if value else 'unknown'


def _application(trial: Mapping[str, Any]) -> Mapping[str, Any]:
    application = trial['application']
    assert isinstance(application, dict)
    return application


# --- per-policy outcome split -------------------------------------------------


def outcome_split(
    trials: Mapping[str, Mapping[str, Any]], planned: Sequence[str]
) -> dict[str, Any]:
    """Return retention, physical non-retention and invalid evaluations over planned pairs."""
    ran = [t for t in planned if t in trials]
    classes = Counter(classification(trials[t]) for t in ran)
    kept = classes[analyse.RETAINED]
    invalid = classes[INVALID]
    physical = {k: v for k, v in sorted(classes.items()) if k not in (analyse.RETAINED, INVALID)}
    valid = len(ran) - invalid
    failures = [t for t in ran if analyse.compare._execution_failure(trials[t])]
    return {
        'planned': len(planned),
        'ran': len(ran),
        'not_run': len(planned) - len(ran),
        'retained': kept,
        'retention_rate': kept / len(planned) if planned else None,
        'retention_wilson95': analyse.wilson(kept, len(planned)),
        'physical_non_retention': sum(physical.values()),
        'physical_non_retention_by_class': physical,
        'invalid_evaluations': invalid,
        'invalid_trials': sorted(t for t in ran if classification(trials[t]) == INVALID),
        'valid_evaluations': valid,
        'retention_rate_of_valid': kept / valid if valid else None,
        'retention_wilson95_of_valid': analyse.wilson(kept, valid),
        'execution_failures': len(failures),
        'execution_failure_trials': sorted(failures),
        'execution_failures_by_classification': dict(
            sorted(Counter(classification(trials[t]) for t in failures).items())
        ),
    }


def usage(trials: Mapping[str, Mapping[str, Any]], planned: Sequence[str]) -> dict[str, Any]:
    """Return effort usage and duration of one policy."""
    ran = [t for t in planned if t in trials]
    durations = [float(_application(trials[t])['duration_s']) for t in ran]
    initial = [
        e for t in ran if (e := analyse.initial_effort(_application(trials[t]))) is not None
    ]
    grasp = [e for t in ran if (e := analyse.grasp_effort(_application(trials[t]))) is not None]
    adjusted = [
        t for t in ran if int(analyse._policy(_application(trials[t])).get('adjustment_count', 0))
    ]
    return {
        'duration_s': analyse._summary(durations),
        'initial_effort': analyse._summary(initial),
        'grasp_effort': analyse._summary(grasp),
        'trials_with_effort_adjustment': len(adjusted),
    }


# --- paired comparisons ------------------------------------------------------


def paired(
    first: Mapping[str, Mapping[str, Any]],
    second: Mapping[str, Mapping[str, Any]],
    pairs: Sequence[str],
) -> dict[str, Any]:
    """Return the paired retention difference and effort and duration differences."""
    table = analyse.discordance(first, second, pairs)
    effort, duration = [], []
    for trial in pairs:
        a, b = _application(first[trial]), _application(second[trial])
        ea, eb = analyse.grasp_effort(a), analyse.grasp_effort(b)
        if ea is not None and eb is not None:
            effort.append(ea - eb)
        duration.append(float(a['duration_s']) - float(b['duration_s']))
    both_valid = [
        t
        for t in pairs
        if classification(first[t]) != INVALID and classification(second[t]) != INVALID
    ]
    valid = analyse.discordance(first, second, both_valid)
    return {
        **table,
        'retention_difference': paired_difference(
            table['both_retained'],
            table['first_only'],
            table['second_only'],
            table['neither_retained'],
        ),
        'valid_pairs': {
            **valid,
            'retention_difference': paired_difference(
                valid['both_retained'],
                valid['first_only'],
                valid['second_only'],
                valid['neither_retained'],
            ),
        },
        'grasp_effort_difference': mean_difference(effort),
        'duration_difference_s': mean_difference(duration),
    }


def _case(
    trial: str,
    memory: Mapping[str, Any],
    other: Mapping[str, Any],
) -> dict[str, Any]:
    used, reason = analyse.memory_use(memory)
    decision = memory.get('decision')
    return {
        'trial': trial,
        'memory_aware': classification(memory),
        'other': classification(other),
        'memory_source': 'memory' if used else f'fallback ({reason})',
        'memory_initial_effort': analyse.initial_effort(_application(memory)),
        'baseline_initial_effort': baseline_effort(decision),
        'other_initial_effort': analyse.initial_effort(_application(other)),
        'memory_grasp_effort': analyse.grasp_effort(_application(memory)),
        'other_grasp_effort': analyse.grasp_effort(_application(other)),
    }


def cases(
    policies: Mapping[str, Mapping[str, Mapping[str, Any]]], pairs: Sequence[str]
) -> dict[str, Any]:
    """Return, per other policy, the pairs memory_aware improves and worsens."""
    memory = policies['memory_aware']
    report = {}
    for other in POLICY_ORDER:
        if other == 'memory_aware':
            continue
        improves = [t for t in pairs if retained(memory[t]) and not retained(policies[other][t])]
        worsens = [t for t in pairs if retained(policies[other][t]) and not retained(memory[t])]
        report[other] = {
            'improves': [_case(t, memory[t], policies[other][t]) for t in improves],
            'worsens': [_case(t, memory[t], policies[other][t]) for t in worsens],
        }
    return report


# --- memory decisions and their origin ----------------------------------------


def history_grid(labelling: Path) -> dict[str, Any]:
    """Return the labelled history: each experience and each task's effort grid."""
    experiences: dict[str, dict[str, Any]] = {}
    grid: dict[tuple[str, str], dict[float, str]] = defaultdict(dict)
    for row in analyse.compare._lines(labelling):
        trial_id = str(row['trial_id'])
        object_name, _, load = trial_parts(trial_id)
        effort = float(trial_id.rsplit('-e', 1)[1])
        status = str(row['status'])
        if status == 'labelled':
            state = str(row['supervisory_outcome'])
        elif status == INVALID:
            state = INVALID
        else:
            state = 'not_stored'
        grid[(object_name, load)][effort] = state
        if row.get('experience_id'):
            experiences[str(row['experience_id'])] = {
                'object': object_name,
                'load': load,
                'effort': effort,
                'state': state,
            }
    return {'experiences': experiences, 'grid': grid}


def _entries(decision: Mapping[str, Any]) -> list[Mapping[str, Any]]:
    eligibility = decision.get('eligibility')
    if not isinstance(eligibility, dict):
        return []
    return [e for e in eligibility.get('entries', []) if isinstance(e, dict)]


def _entry_effort(entry: Mapping[str, Any]) -> float | None:
    parameters = entry.get('parameters')
    if isinstance(parameters, dict) and parameters.get('initial_effort') is not None:
        return float(parameters['initial_effort'])
    return None


def origin(trial: str, decision: Mapping[str, Any], history: Mapping[str, Any]) -> dict[str, Any]:
    """Return the evidence behind a memory decision and the class of its origin."""
    object_name, _, load = trial_parts(trial)
    grid = history['grid'].get((object_name, load), {})
    experiences = history['experiences']
    assert isinstance(experiences, dict)

    def described(entry: Mapping[str, Any]) -> dict[str, Any]:
        known = experiences.get(str(entry.get('experience_id')), {})
        return {
            'experience_id': entry.get('experience_id'),
            'effort': _entry_effort(entry),
            'task': f'{known.get("object")}/{known.get("load")}' if known else None,
            'same_task': bool(known) and (known['object'], known['load']) == (object_name, load),
        }

    entries = _entries(decision)
    supporting = [described(e) for e in entries if e.get('role') == 'supporting']
    negative = [described(e) for e in entries if e.get('role') == 'negative']
    findings = (decision.get('negative_evidence') or {}).get('findings') or []
    # Every non-supporting item the decision saw (negative and rejected entries,
    # negative-evidence findings), resolved through the labelled history: an
    # advisory "indirect negative" finding may be a supervised failure or an
    # invalid evaluation, and only the former is evidence of failure.
    seen: dict[str, dict[str, Any]] = {}
    for item in [*(e for e in entries if e.get('role') != 'supporting'), *findings]:
        experience = str(item.get('experience_id'))
        known = experiences.get(experience, {})
        seen.setdefault(
            experience,
            {
                'experience_id': experience,
                'role': item.get('role') or f'finding ({item.get("verdict", "")})',
                'effort': known.get('effort', _entry_effort(item)),
                'task': f'{known.get("object")}/{known.get("load")}' if known else None,
                'state': known.get('state', 'not in the labelled history'),
            },
        )
    non_supporting = sorted(seen.values(), key=lambda x: (x['effort'] is None, x['effort'] or 0))
    failures = [x for x in non_supporting if x['state'] == 'failure']
    invalid = [x for x in non_supporting if x['state'] == INVALID]
    incomplete = {f'{k:g}': v for k, v in sorted(grid.items()) if v in (INVALID, 'not_stored')}
    failed = {f'{k:g}': v for k, v in sorted(grid.items()) if v == 'failure'}
    if failures:
        kind = FAILURE_EVIDENCE
    elif incomplete or invalid:
        kind = INCOMPLETE
    else:
        kind = SUCCESSES
    return {
        'trial': trial,
        'origin': kind,
        'supporting': supporting,
        'negative': negative,
        'negative_findings': len(findings),
        'non_supporting': non_supporting,
        'failure_evidence': failures,
        'invalid_evidence': invalid,
        'same_task_history': {f'{k:g}': v for k, v in sorted(grid.items())},
        'same_task_incomplete': incomplete,
        'same_task_failures': failed,
        'other_task_support': sum(1 for s in supporting if not s['same_task']),
    }


def memory_effects(
    memory: Mapping[str, Mapping[str, Any]],
    pairs: Sequence[str],
    history: Mapping[str, Any] | None,
) -> dict[str, Any]:
    """Return recommendation and fallback rates, effort changes and their origins."""
    recommended: list[str] = []
    changed: list[str] = []
    fallback: Counter[str] = Counter()
    deltas: list[float] = []
    for trial in pairs:
        used, reason = analyse.memory_use(memory[trial])
        if not used:
            fallback[reason] += 1
            continue
        recommended.append(trial)
        effort = analyse.initial_effort(_application(memory[trial]))
        base = baseline_effort(memory[trial].get('decision'))
        if effort is not None and base is not None:
            deltas.append(effort - base)
            if abs(effort - base) > EPSILON:
                changed.append(trial)
    n = len(pairs)
    origins = []
    if history is not None:
        for trial in changed:
            decision = memory[trial].get('decision')
            if isinstance(decision, dict):
                entry = origin(trial, decision, history)
                entry['initial_effort'] = analyse.initial_effort(_application(memory[trial]))
                entry['baseline_initial_effort'] = baseline_effort(decision)
                entry['classification'] = classification(memory[trial])
                origins.append(entry)
    fallback_trials = [t for t in pairs if not analyse.memory_use(memory[t])[0]]
    return {
        'pairs': n,
        'recommended': len(recommended),
        'recommendation_rate': len(recommended) / n if n else None,
        'recommendation_wilson95': analyse.wilson(len(recommended), n),
        'fallbacks': n - len(recommended),
        'fallback_rate': (n - len(recommended)) / n if n else None,
        'fallback_reasons': dict(sorted(fallback.items())),
        'fallback_tasks': dict(
            sorted(Counter('/'.join(trial_parts(t)[::2]) for t in fallback_trials).items())
        ),
        'initial_effort_changed': len(changed),
        'initial_effort_change_rate': len(changed) / n if n else None,
        'initial_effort_delta': dict(sorted(Counter(f'{d:+g}' for d in deltas).items())),
        'changed_trials': changed,
        'origins': origins,
        'origin_counts': dict(sorted(Counter(o['origin'] for o in origins).items())),
    }


# --- strata ------------------------------------------------------------------


def strata(
    policies: Mapping[str, Mapping[str, Mapping[str, Any]]],
    pairs: Sequence[str],
    key: str,
) -> dict[str, Any]:
    """Return retention per policy within each category or object."""
    memory = policies['memory_aware']
    groups: dict[str, list[str]] = defaultdict(list)
    for trial in pairs:
        if key == 'category':
            name = decision_category(memory[trial].get('decision'))
        else:
            name = trial_parts(trial)[0]
        groups[name].append(trial)
    report = {}
    for name, trials in sorted(groups.items()):
        entry: dict[str, Any] = {'pairs': len(trials)}
        for policy in POLICY_ORDER:
            kept = sum(1 for t in trials if retained(policies[policy][t]))
            invalid = sum(1 for t in trials if classification(policies[policy][t]) == INVALID)
            entry[policy] = {
                'retained': kept,
                'invalid': invalid,
                'rate': kept / len(trials),
                'wilson95': analyse.wilson(kept, len(trials)),
            }
        entry['memory_recommended'] = sum(1 for t in trials if analyse.memory_use(memory[t])[0])
        report[name] = entry
    return report


# --- matched comparator sensitivity -------------------------------------------


def _choose(shares: Mapping[float, float], baseline: float) -> float:
    """Highest share; ties closest to the baseline, then lower (the comparator's rule)."""
    return min(shares, key=lambda e: (-round(shares[e], 12), abs(e - baseline), e))


def comparator_sensitivity(
    choice: Mapping[str, Any], history: Mapping[str, Any]
) -> dict[str, Any]:
    """Return the matched comparator's choice under other treatments of invalid trials."""
    counts: dict[float, Counter[str]] = defaultdict(Counter)
    for states in history['grid'].values():
        for effort, state in states.items():
            counts[effort][state] += 1
    baseline = float(str(choice['baseline']))
    rules = {
        'as_frozen: successes / stored trials (invalid count as non-success)': lambda c: (
            c['success'] / (c['success'] + c['failure'] + c[INVALID])
        ),
        'invalid excluded: successes / valid trials': lambda c: (
            c['success'] / (c['success'] + c['failure'])
        ),
        'all planned: successes / planned trials (not stored count as non-success)': lambda c: (
            c['success'] / sum(c.values())
        ),
    }
    table = {
        f'{effort:g}': {
            'planned': sum(c.values()),
            'success': c['success'],
            'failure': c['failure'],
            'invalid_evaluation': c[INVALID],
            'not_stored': c['not_stored'],
        }
        for effort, c in sorted(counts.items())
    }
    report: dict[str, Any] = {
        'descriptive_only': True,
        'note': 'the frozen comparator is unchanged; no trial is rerun with another value',
        'frozen_choice': choice['effort'],
        'baseline': baseline,
        'history_counts': table,
        'rules': {},
    }
    frozen = {float(str(c['effort'])): float(str(c['share'])) for c in choice['candidates']}
    for name, rule in rules.items():
        shares = {e: float(rule(c)) for e, c in counts.items()}  # type: ignore[no-untyped-call]
        report['rules'][name] = {
            'shares': {f'{e:g}': s for e, s in sorted(shares.items())},
            'choice': _choose(shares, baseline),
        }
    as_frozen = report['rules'][next(iter(rules))]['shares']
    report['reproduces_frozen_shares'] = all(
        abs(as_frozen[f'{e:g}'] - s) < EPSILON for e, s in frozen.items()
    )
    return report


# --- driver ---------------------------------------------------------------------


def identical_configuration(
    policies: Mapping[str, Mapping[str, Mapping[str, Any]]], pairs: Sequence[str]
) -> dict[str, Any]:
    """Return adaptive against memory_aware over the pairs both ran with the same parameters.

    There the two arms run the same controller with the same initial
    parameters (memory fell back, or recommended the baseline values), so
    any discordance is run-to-run variation of the simulation, not memory.
    """

    def parameters(trial: Mapping[str, Any]) -> object:
        return analyse._policy(_application(trial)).get('initial_parameters')

    adaptive, memory = policies['adaptive'], policies['memory_aware']
    same = [
        t
        for t in pairs
        if parameters(adaptive[t]) is not None and parameters(adaptive[t]) == parameters(memory[t])
    ]
    different = [t for t in pairs if t not in same]
    return {
        'note': 'same controller, same initial parameters: discordance is run-to-run variation',
        'pairs': len(same),
        'adaptive_vs_memory_aware': paired(adaptive, memory, same),
        'different_parameters': {
            'pairs': len(different),
            'adaptive_vs_memory_aware': paired(adaptive, memory, different),
        },
    }


def evaluate(directory: Path, labelling: Path | None = None) -> dict[str, Any]:
    """Return the comparative evaluation of one condition and gripper."""
    base = analyse.analyse(directory)
    experiment = json.loads((directory / 'experiment.json').read_text(encoding='utf-8'))
    planned = [str(t) for g in experiment['groups'] for t in g['pairs']]
    ids = [f'v2-{t.split("/", 1)[1].replace("/", "-")}' for t in planned]
    policies = {p: analyse.load_policy(directory / p) for p in POLICY_ORDER}
    complete = [t for t in ids if all(t in policies[p] for p in POLICY_ORDER)]
    history = history_grid(labelling) if labelling is not None else None
    report: dict[str, Any] = {
        'comparative': COMPARATIVE,
        'condition': base['condition'],
        'gripper': base['gripper'],
        'history_sha256': base['history_sha256'],
        'matched_choice': {k: base['matched_choice'][k] for k in ('effort', 'baseline', 'unit')},
        'planned_pairs': len(ids),
        'complete_pairs': len(complete),
        'incomplete_pairs': base['incomplete_pairs'],
        'outcomes': {p: outcome_split(policies[p], ids) for p in POLICY_ORDER},
        'usage': {p: usage(policies[p], ids) for p in POLICY_ORDER},
        'paired': {f'{a}_vs_{b}': paired(policies[a], policies[b], complete) for a, b in PAIRS},
        'memory': memory_effects(policies['memory_aware'], complete, history),
        'identical_configuration': identical_configuration(policies, complete),
        'by_category': strata(policies, complete, 'category'),
        'by_object': strata(policies, complete, 'object'),
        'cases': cases(policies, complete),
        'analyse': base,
    }
    if history is not None:
        report['comparator_sensitivity'] = comparator_sensitivity(base['matched_choice'], history)
    return report


def _pooled(reports: Iterable[Mapping[str, Any]]) -> dict[str, Any]:
    """Return the retention of each policy pooled over grippers (descriptive)."""
    pooled = {}
    reports = list(reports)
    for policy in POLICY_ORDER:
        kept = sum(int(r['outcomes'][policy]['retained']) for r in reports)
        planned = sum(int(r['outcomes'][policy]['planned']) for r in reports)
        invalid = sum(int(r['outcomes'][policy]['invalid_evaluations']) for r in reports)
        pooled[policy] = {
            'retained': kept,
            'planned': planned,
            'invalid_evaluations': invalid,
            'rate': kept / planned if planned else None,
            'wilson95': analyse.wilson(kept, planned),
        }
    return pooled


# --- Markdown tables ------------------------------------------------------------


def _pct(value: float | None) -> str:
    return '-' if value is None else f'{100 * value:.1f} %'


def _ci(interval: Sequence[float] | None, percent: bool = True) -> str:
    if interval is None:
        return '-'
    low, high = interval
    if percent:
        return f'[{100 * low:.1f}, {100 * high:.1f}]'
    return f'[{low:.3g}, {high:.3g}]'


def _num(value: float | None, digits: int = 3) -> str:
    return '-' if value is None else f'{value:.{digits}g}'


def _table(header: Sequence[str], rows: Iterable[Sequence[object]]) -> list[str]:
    lines = ['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)]
    lines += ['| ' + ' | '.join(str(c) for c in row) + ' |' for row in rows]
    return [*lines, '']


def render_gripper(report: Mapping[str, Any]) -> list[str]:
    """Return the Markdown tables of one gripper's comparative evaluation."""
    out = [f'## {report["gripper"]} ({report["condition"]})', '']
    matched = report['matched_choice']
    out.append(
        f'{report["complete_pairs"]} of {report["planned_pairs"]} planned pairs complete; '
        f'matched comparator {matched["effort"]:g} {matched["unit"]} '
        f'(baseline {matched["baseline"]:g}).'
    )
    out.append('')
    out.append('### Outcomes (denominator: planned pairs)')
    out.append('')
    out += _table(
        (
            'Policy',
            'Retained',
            'Rate',
            'Wilson 95 %',
            'Physical non-retention',
            'Invalid evaluations',
            'Retention of valid',
            'Execution failures',
            'Not run',
        ),
        (
            (
                p,
                o['retained'],
                _pct(o['retention_rate']),
                _ci(o['retention_wilson95']),
                o['physical_non_retention'],
                o['invalid_evaluations'],
                f'{_pct(o["retention_rate_of_valid"])} {_ci(o["retention_wilson95_of_valid"])}',
                o['execution_failures'],
                o['not_run'],
            )
            for p, o in report['outcomes'].items()
        ),
    )
    classes = sorted(
        {c for o in report['outcomes'].values() for c in o['physical_non_retention_by_class']}
    )
    if classes:
        out.append('Physical non-retention by class:')
        out.append('')
        out += _table(
            ('Policy', *classes),
            (
                (p, *(o['physical_non_retention_by_class'].get(c, 0) for c in classes))
                for p, o in report['outcomes'].items()
            ),
        )
    out.append('### Paired retention differences (first minus second, complete pairs)')
    out.append('')
    out += _table(
        (
            'Comparison',
            'Pairs',
            'First only',
            'Second only',
            'Difference',
            'Newcombe 95 %',
            'Sign test p (descriptive)',
            'Valid pairs: difference [95 %]',
        ),
        (
            (
                name.replace('_vs_', ' vs '),
                d['pairs'],
                d['first_only'],
                d['second_only'],
                _pct(d['retention_difference']['difference']),
                _ci(d['retention_difference']['ci95']),
                _num(d['sign_test_p_descriptive']),
                f'{d["valid_pairs"]["pairs"]}: '
                f'{_pct(d["valid_pairs"]["retention_difference"]["difference"])} '
                f'{_ci(d["valid_pairs"]["retention_difference"]["ci95"])}',
            )
            for name, d in report['paired'].items()
        ),
    )
    out.append('### Effort and duration')
    out.append('')
    out += _table(
        (
            'Policy',
            'Initial effort mean',
            'Initial effort values',
            'Grasp effort mean',
            'Grasp effort range',
            'Trials adjusted',
            'Duration mean (s)',
            'Duration median (s)',
        ),
        (
            (
                p,
                _num(u['initial_effort'].get('mean')),
                ', '.join(
                    f'{k}: {v}' for k, v in u['initial_effort'].get('distribution', {}).items()
                ),
                _num(u['grasp_effort'].get('mean')),
                f'{_num(u["grasp_effort"].get("min"))}-{_num(u["grasp_effort"].get("max"))}',
                u['trials_with_effort_adjustment'],
                _num(u['duration_s'].get('mean')),
                _num(u['duration_s'].get('median')),
            )
            for p, u in report['usage'].items()
        ),
    )
    out += _table(
        (
            'Comparison',
            'Grasp effort difference mean [95 %]',
            'Duration difference mean (s) [95 %]',
        ),
        (
            (
                name.replace('_vs_', ' vs '),
                f'{_num(d["grasp_effort_difference"]["mean"])} '
                f'{_ci(d["grasp_effort_difference"]["ci95"], percent=False)}',
                f'{_num(d["duration_difference_s"]["mean"])} '
                f'{_ci(d["duration_difference_s"]["ci95"], percent=False)}',
            )
            for name, d in report['paired'].items()
        ),
    )
    memory = report['memory']
    out.append('### Memory decisions')
    out.append('')
    out += _table(
        (
            'Pairs',
            'Recommended',
            'Wilson 95 %',
            'Fallbacks',
            'Initial effort changed',
            'Change (memory minus baseline)',
        ),
        (
            (
                memory['pairs'],
                f'{memory["recommended"]} ({_pct(memory["recommendation_rate"])})',
                _ci(memory['recommendation_wilson95']),
                f'{memory["fallbacks"]} ({_pct(memory["fallback_rate"])})',
                f'{memory["initial_effort_changed"]} '
                f'({_pct(memory["initial_effort_change_rate"])})',
                ', '.join(f'{k}: {v}' for k, v in memory['initial_effort_delta'].items()),
            ),
        ),
    )
    if memory['fallback_reasons']:
        out += _table(('Fallback reason', 'Trials'), memory['fallback_reasons'].items())
        out += _table(('Fallback task (object/load)', 'Trials'), memory['fallback_tasks'].items())
    if memory['origins']:
        out.append('Origin of every effort change:')
        out.append('')
        out += _table(
            (
                'Trial',
                'Effort (baseline)',
                'Outcome',
                'Origin',
                'Supporting efforts',
                'Non-supporting evidence (effort: labelled state)',
                'Same-task history',
            ),
            (
                (
                    o['trial'],
                    f'{o["initial_effort"]:g} ({o["baseline_initial_effort"]:g})',
                    o['classification'],
                    o['origin'],
                    ', '.join(
                        f'{s["effort"]:g}' + ('' if s['same_task'] else '*')
                        for s in o['supporting']
                    ),
                    ', '.join(
                        f'{_num(x["effort"])}: {x["state"]}'
                        + ('' if x['task'] == '/'.join(trial_parts(o['trial'])[::2]) else '*')
                        for x in o['non_supporting']
                    )
                    or '-',
                    ', '.join(f'{k}:{v}' for k, v in o['same_task_history'].items()),
                )
                for o in memory['origins']
            ),
        )
        out.append('`*` experience of another task.')
        out.append('')
    same = report['identical_configuration']
    out.append('### adaptive vs memory_aware by whether the initial parameters were identical')
    out.append('')
    out += _table(
        ('Initial parameters', 'Pairs', 'adaptive only', 'memory_aware only', 'Difference [95 %]'),
        (
            (
                label,
                d['pairs'],
                d['first_only'],
                d['second_only'],
                f'{_pct(d["retention_difference"]["difference"])} '
                f'{_ci(d["retention_difference"]["ci95"])}',
            )
            for label, d in (
                ('identical (run-to-run variation)', same['adaptive_vs_memory_aware']),
                ('different', same['different_parameters']['adaptive_vs_memory_aware']),
            )
        ),
    )
    for key, title in (('by_category', 'category'), ('by_object', 'object')):
        out.append(f'### Retention by {title} (retained / pairs, invalid in brackets)')
        out.append('')
        out += _table(
            (title.capitalize(), 'Pairs', *POLICY_ORDER, 'Memory recommended'),
            (
                (
                    name,
                    e['pairs'],
                    *(f'{e[p]["retained"]} ({e[p]["invalid"]})' for p in POLICY_ORDER),
                    e['memory_recommended'],
                )
                for name, e in report[key].items()
            ),
        )
    out.append('### Where memory_aware improves or worsens the outcome')
    out.append('')
    for other, entry in report['cases'].items():
        for direction in ('improves', 'worsens'):
            rows = entry[direction]
            out.append(f'**{direction} vs {other}: {len(rows)}**')
            out.append('')
            if rows:
                out += _table(
                    (
                        'Trial',
                        'memory_aware',
                        other,
                        'Memory source',
                        'Initial effort (baseline / other)',
                        'Grasp effort (other)',
                    ),
                    (
                        (
                            c['trial'],
                            c['memory_aware'],
                            c['other'],
                            c['memory_source'],
                            f'{_num(c["memory_initial_effort"])} '
                            f'({_num(c["baseline_initial_effort"])} / '
                            f'{_num(c["other_initial_effort"])})',
                            f'{_num(c["memory_grasp_effort"])} ({_num(c["other_grasp_effort"])})',
                        )
                        for c in rows
                    ),
                )
    sensitivity = report.get('comparator_sensitivity')
    if sensitivity:
        out.append('### Matched comparator: descriptive sensitivity to invalid and missing trials')
        out.append('')
        out.append(
            f'Frozen choice {sensitivity["frozen_choice"]:g} '
            f'(baseline {sensitivity["baseline"]:g}); '
            f'shares reproduced: {sensitivity["reproduces_frozen_shares"]}. Descriptive only: '
            'the comparator is unchanged and nothing is rerun.'
        )
        out.append('')
        efforts = list(sensitivity['history_counts'])
        out += _table(
            ('History trials', *efforts),
            [
                (k, *(sensitivity['history_counts'][e][k] for e in efforts))
                for k in ('planned', 'success', 'failure', 'invalid_evaluation', 'not_stored')
            ],
        )
        out += _table(
            ('Rule', *efforts, 'Choice'),
            (
                (name, *(_pct(r['shares'][e]) for e in efforts), f'{r["choice"]:g}')
                for name, r in sensitivity['rules'].items()
            ),
        )
    return out


def render(result: Mapping[str, Any]) -> str:
    """Return the Markdown tables of a whole condition."""
    out = [
        f'# Comparative evaluation: {result["directory"]}',
        '',
        f'Generated by `{COMPARATIVE}`.',
        '',
    ]
    out.append('## Pooled over grippers (descriptive)')
    out.append('')
    out += _table(
        ('Policy', 'Retained / planned', 'Rate', 'Wilson 95 %', 'Invalid evaluations'),
        (
            (
                p,
                f'{e["retained"]}/{e["planned"]}',
                _pct(e['rate']),
                _ci(e['wilson95']),
                e['invalid_evaluations'],
            )
            for p, e in result['pooled_descriptive'].items()
        ),
    )
    for report in result['grippers'].values():
        out += render_gripper(report)
    return '\n'.join(out).rstrip() + '\n'


def main(argv: Sequence[str] | None = None) -> int:
    """Evaluate every gripper of one condition directory."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path, help='<output>/<condition>')
    parser.add_argument('--labelling', action='append', default=[], help='gripper=labelling.jsonl')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--markdown', type=Path, default=None)
    args = parser.parse_args(argv)
    labelling = dict(entry.split('=', 1) for entry in args.labelling)
    grippers = sorted(p.name for p in args.directory.iterdir() if (p / 'experiment.json').exists())
    reports = {
        g: evaluate(args.directory / g, Path(labelling[g]) if g in labelling else None)
        for g in grippers
    }
    result = {
        'comparative': COMPARATIVE,
        'directory': str(args.directory),
        'grippers': reports,
        'pooled_descriptive': _pooled(reports.values()),
    }
    args.output.write_text(json.dumps(result, indent=1, default=str) + '\n', encoding='utf-8')
    if args.markdown is not None:
        args.markdown.write_text(render(result), encoding='utf-8')
    for g, r in reports.items():
        line = ', '.join(
            f'{p} {r["outcomes"][p]["retained"]}/{r["outcomes"][p]["planned"]}'
            for p in POLICY_ORDER
        )
        print(f'{g}: {r["complete_pairs"]}/{r["planned_pairs"]} complete; {line}')
    print(f'-> {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

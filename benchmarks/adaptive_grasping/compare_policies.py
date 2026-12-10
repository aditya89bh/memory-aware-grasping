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
Paired comparison of two benchmark runs (conventional comparator, adaptive).

Joins two benchmark.py outputs by trial id (the same scenarios under the
same conditions) and reports, per gripper and for a set of repetitions:
retention (criterion v2), the paired table of classifications, invalid
evaluations, application trial duration, effort usage, corrective
actions (effort adjustments), load displacement and execution failures.
Reads files only; nothing is run.

    python benchmarks/adaptive_grasping/compare_policies.py \
        --conventional results/adaptive_grasping/development/conventional \
        --adaptive results/adaptive_grasping/development/adaptive \
        --output results/adaptive_grasping/development/comparison.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterable, Iterator, Mapping, Sequence
import gzip
import json
from pathlib import Path
import statistics
import sys

BOTH = 'retained -> retained'
FAILED_STATUSES = ('failed', 'rejected', 'timed_out', 'unresolved', 'communication_failure')


def _lines(path: Path) -> Iterator[dict[str, object]]:
    """Yield the JSON lines of ``path`` or, if only that exists, ``path``.gz."""
    packed = path.with_name(path.name + '.gz')
    if not path.exists() and not packed.exists():
        return
    with (
        path.open(encoding='utf-8') if path.exists() else gzip.open(packed, 'rt', encoding='utf-8')
    ) as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def _by_id(rows: Iterable[dict[str, object]]) -> dict[str, dict[str, object]]:
    return {str(row['trial_id']): row for row in rows}


def load_run(directory: Path) -> dict[str, dict[str, object]]:
    """Return each trial's application, evaluation and load rows by trial id."""
    applications = _by_id(_lines(directory / 'application.jsonl'))
    evaluations = _by_id(_lines(directory / 'evaluation_v2.jsonl'))
    loads = _by_id(_lines(directory / 'load.jsonl'))
    return {
        trial: {
            'application': applications[trial],
            'evaluation': evaluations[trial],
            'load': loads.get(trial, {}),
        }
        for trial in evaluations
        if trial in applications
    }


def repetition(trial_id: str) -> int:
    """Return a v2 trial id's repetition (``...-r<n>-<load>``)."""
    for part in trial_id.split('-'):
        if part.startswith('r') and part[1:].isdigit():
            return int(part[1:])
    raise ValueError(f'no repetition in {trial_id!r}')


def _grasp_effort(application: Mapping[str, object]) -> float | None:
    policy = application['policy']
    assert isinstance(policy, dict)
    if policy.get('kind') == 'adaptive':
        final = policy.get('final_effort')
        if final is not None:
            return float(final)
        # The limit became unknown (no answer): count the largest requested.
        values = [float(policy.get('initial_effort') or 0.0)]
        values += [float(a.get('to', 0.0)) for a in policy.get('adjustments', [])]
        return max(values)
    commands = application['commands']
    assert isinstance(commands, list)
    for command in commands:
        if command.get('operation') == 'grasp':
            return float(command['resolved']['effort']['value'])
    return None


def _statuses(application: Mapping[str, object]) -> list[str]:
    commands = application['commands']
    assert isinstance(commands, list)
    found = []
    for command in commands:
        result = command.get('result') or {}
        found.append(f'{command.get("operation")}:{result.get("status")}')
    return found


def _execution_failure(trial: Mapping[str, object]) -> bool:
    application = trial['application']
    assert isinstance(application, dict)
    policy = application['policy']
    assert isinstance(policy, dict)
    load = trial['load']
    assert isinstance(load, dict)
    if load.get('release_problem'):
        return True
    if policy.get('final_state') == 'recovery_required':
        return True
    return any(status.split(':')[1] in FAILED_STATUSES for status in _statuses(application))


def _mean(values: Sequence[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _median(values: Sequence[float]) -> float | None:
    return statistics.median(values) if values else None


def metrics(trials: Mapping[str, Mapping[str, object]]) -> dict[str, object]:
    """Return one policy's metrics over ``trials``."""
    classes: Counter[str] = Counter()
    durations, efforts, displacements = [], [], []
    adjustments = adjusted = failures = 0
    terminations: Counter[str] = Counter()
    statuses: Counter[str] = Counter()
    for trial in trials.values():
        application, evaluation = trial['application'], trial['evaluation']
        assert isinstance(application, dict) and isinstance(evaluation, dict)
        policy = application['policy']
        classification = str(evaluation['classification'])
        classes[classification] += 1
        durations.append(float(application['duration_s']))
        effort = _grasp_effort(application)
        if effort is not None:
            efforts.append(effort)
        count = int(policy.get('adjustment_count', 0))
        adjustments += count
        adjusted += 1 if count else 0
        terminations[str(policy.get('termination') or '-')] += 1
        statuses.update(_statuses(application))
        failures += 1 if _execution_failure(trial) else 0
        if classification != 'invalid_evaluation':
            value = evaluation['measurements'].get('load_displacement_m')
            if value is not None:
                displacements.append(float(value))
    return {
        'trials': len(trials),
        'retained': classes['retained'],
        'retention_rate': classes['retained'] / len(trials) if trials else None,
        'invalid_evaluation': classes['invalid_evaluation'],
        'classifications': dict(sorted(classes.items())),
        'mean_duration_s': _mean(durations),
        'mean_grasp_effort': _mean(efforts),
        'max_grasp_effort': max(efforts) if efforts else None,
        'adjustments': adjustments,
        'trials_adjusted': adjusted,
        'median_load_displacement_m': _median(displacements),
        'mean_load_displacement_m': _mean(displacements),
        'execution_failures': failures,
        'terminations': dict(sorted(terminations.items())),
        'command_statuses': dict(sorted(statuses.items())),
    }


def compare(
    conventional: Mapping[str, Mapping[str, object]],
    adaptive: Mapping[str, Mapping[str, object]],
    repetitions: Sequence[int] | None = None,
) -> dict[str, object]:
    """Return per-gripper paired metrics over the trials both runs share."""
    shared = sorted(set(conventional) & set(adaptive))
    if repetitions is not None:
        shared = [t for t in shared if repetition(t) in repetitions]
    grippers = sorted({str(conventional[t]['evaluation']['gripper']) for t in shared})  # type: ignore[index]
    report: dict[str, object] = {
        'repetitions': list(repetitions) if repetitions is not None else 'all',
        'unpaired': sorted(set(conventional) ^ set(adaptive)),
    }
    for gripper in grippers:
        ids = [t for t in shared if conventional[t]['evaluation']['gripper'] == gripper]  # type: ignore[index]
        pairs: Counter[str] = Counter()
        changed = []
        for trial in ids:
            before = str(conventional[trial]['evaluation']['classification'])  # type: ignore[index]
            after = str(adaptive[trial]['evaluation']['classification'])  # type: ignore[index]
            pairs[f'{before} -> {after}'] += 1
            if before != after:
                changed.append(f'{trial}: {before} -> {after}')
        report[gripper] = {
            'paired_trials': len(ids),
            'conventional': metrics({t: conventional[t] for t in ids}),
            'adaptive': metrics({t: adaptive[t] for t in ids}),
            'paired_classifications': dict(sorted(pairs.items())),
            'retained_only_conventional': sum(
                v for k, v in pairs.items() if k.startswith('retained ->') and k != BOTH
            ),
            'retained_only_adaptive': sum(
                v for k, v in pairs.items() if k.endswith('-> retained') and k != BOTH
            ),
            'changed': changed,
        }
    return report


def main(argv: Sequence[str] | None = None) -> int:
    """Compare two runs and write the report."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--conventional', type=Path, required=True)
    parser.add_argument('--adaptive', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--untuned-repetitions', type=int, nargs='*', default=[1, 2])
    arguments = parser.parse_args(argv)
    conventional = load_run(arguments.conventional)
    adaptive = load_run(arguments.adaptive)
    report = {
        'conventional': str(arguments.conventional),
        'adaptive': str(arguments.adaptive),
        'all': compare(conventional, adaptive),
        'untuned_repetitions': compare(conventional, adaptive, arguments.untuned_repetitions),
    }
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    for gripper, entry in report['all'].items():  # type: ignore[attr-defined]
        if isinstance(entry, dict):
            c, a = entry['conventional'], entry['adaptive']
            print(
                f'{gripper}: retained {c["retained"]}/{c["trials"]} vs {a["retained"]}/'
                f'{a["trials"]}; invalid {c["invalid_evaluation"]} vs {a["invalid_evaluation"]}; '
                f'only-conv {entry["retained_only_conventional"]}, only-adaptive '
                f'{entry["retained_only_adaptive"]}'
            )
    return 0


if __name__ == '__main__':
    sys.exit(main())

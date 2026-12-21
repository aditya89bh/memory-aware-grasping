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
Sensor authorisation assessment: the declared acceptance gates (05C).

Applies gates G1 to G6 of the targeted validation protocol
(docs/architecture/outcome-sensing-investigation.md, section 10.5) to the
recorded analysis (``analysis.json`` of analyse_targeted.py) and to the C08
recordings (pooled for G4). The gates are experimental acceptance gates
for this simulation experiment, not a safety certification. A failed gate
means the sensor is **not** authorised; nothing here changes the
criterion, the sensor model or a threshold.

    python benchmarks/outcome_sensing/authorisation_assessment.py \
        results/outcome_sensing/targeted_validation \
        --c08 results/outcome_sensing/validation
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Mapping, Sequence
import importlib.util
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent


def _module(name: str, file: str) -> object:
    spec = importlib.util.spec_from_file_location(name, HERE / file)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


analyse_targeted = _module('outcome_sensing_analyse_targeted', 'analyse_targeted.py')
reconcile = _module('outcome_sensing_reconcile', 'reconcile_validation.py')

ASSESSMENT = 'bench-laser-authorisation-assessment/1'
MIN_FAILURES = 60
MIN_FAILURES_PER_GRIPPER = 20
FAILURE_CAP_PER_OBJECT = 4
MIN_SUCCESS_CORRECT = 0.90
CLUSTER = 3
# Fields of the reference that must never appear in a bench record.
EVALUATOR_FIELDS = frozenset(
    {'classification', 'v2', 'measurements', 'criteria', 'rule_version', 'evaluator'}
)


def capped_failures(per_object: Mapping[str, int]) -> dict[str, object]:
    """Return the gate's failure count: at most ``FAILURE_CAP_PER_OBJECT`` per object."""
    per_gripper: Counter[str] = Counter()
    raw: Counter[str] = Counter()
    for key, count in per_object.items():
        gripper = key.split('/', 1)[0]
        raw[gripper] += count
        per_gripper[gripper] += min(count, FAILURE_CAP_PER_OBJECT)
    largest = max(per_object.items(), key=lambda item: item[1], default=('', 0))
    return {
        'counted': sum(per_gripper.values()),
        'counted_per_gripper': dict(sorted(per_gripper.items())),
        'raw': sum(raw.values()),
        'raw_per_gripper': dict(sorted(raw.items())),
        'objects_with_failures': len(per_object),
        'largest_object': {'object': largest[0], 'failures': largest[1]},
    }


def gate_failures(analysis: Mapping[str, object]) -> dict[str, object]:
    """G1: enough valid failures, per gripper, with the per-object cap."""
    counts = capped_failures(analysis['valid_failures_per_object'])  # type: ignore[arg-type]
    per_gripper = counts['counted_per_gripper']
    assert isinstance(per_gripper, dict)
    passed = counts['counted'] >= MIN_FAILURES and all(  # type: ignore[operator]
        per_gripper.get(g, 0) >= MIN_FAILURES_PER_GRIPPER for g in ('franka_hand', 'robotiq_2f85')
    )
    return {'passed': passed, **counts}


def gate_false_success(analysis: Mapping[str, object]) -> dict[str, object]:
    """G2: no natural valid failure confirmed as success."""
    natural = analysis['natural']
    assert isinstance(natural, Mapping)
    false_success = natural['false_success']
    assert isinstance(false_success, Mapping)
    by_gripper = analysis['natural_by_gripper']
    assert isinstance(by_gripper, Mapping)
    return {
        'passed': false_success['k'] == 0,
        'false_success': false_success,
        'per_gripper': {g: s['false_success'] for g, s in by_gripper.items()},
    }


def gate_invalid_data(analysis: Mapping[str, object]) -> dict[str, object]:
    """G3: abstention or rejection on invalid, missing and occluded data."""
    faults = analysis['offline_faults']
    assert isinstance(faults, Mapping)
    problems: list[str] = []
    for name in analyse_targeted.ABSTAIN_FAULTS:  # type: ignore[attr-defined]
        result = faults[name]
        if result['became_success'] or result['false_success']:
            problems.append(f'{name}: success created')
    occlusion_false_success = {
        name: faults[name]['false_success']
        for name in faults
        if name not in analyse_targeted.ABSTAIN_FAULTS  # type: ignore[attr-defined]
    }
    path = analysis['path_check']
    assert isinstance(path, Mapping)
    groups = path['by_group']
    assert isinstance(groups, Mapping)
    for group, counts in groups.items():
        if group.startswith('fault_occluder/') and any(
            key.startswith('passed/') for key in counts
        ):
            problems.append(f'{group}: an occluder run passed the beam-path check')
        if group.startswith('natural/') and any(key == 'failed/success' for key in counts):
            # A natural success refused by the check is a lost confirmation, not unsafe.
            pass
    empty = analysis['empty_closures']
    assert isinstance(empty, list)
    if any(row['bench'] == 'success' for row in empty):
        problems.append('an empty closure was confirmed as success')
    natural = analysis['natural']
    assert isinstance(natural, Mapping)
    return {
        'passed': not problems,
        'problems': problems,
        'occlusion_during_load_false_success': occlusion_false_success,
        'beam_path_by_group': groups,
        'empty_closures': [row['bench'] for row in empty],
        'invalid_evaluations': {
            'count': natural['invalid_evaluations'],
            'bench': natural['invalid_evaluation_bench'],
            'note': 'no reference; never counted as correct or wrong',
        },
    }


def gate_successes(analysis: Mapping[str, object], c08: Mapping[str, object]) -> dict[str, object]:
    """G4: at least 90 % of valid successes confirmed, pooled with C08."""
    natural = analysis['natural']
    assert isinstance(natural, Mapping)
    here = natural['success_correct']
    assert isinstance(here, Mapping)
    total = c08['total']
    assert isinstance(total, Mapping)
    c08_k, c08_n = int(total['TP']), int(total['valid_reference_successes'])
    pooled_k, pooled_n = int(here['k']) + c08_k, int(here['n']) + c08_n
    pooled = analyse_targeted.rate(pooled_k, pooled_n)  # type: ignore[attr-defined]
    return {
        'passed': pooled_n > 0 and pooled_k / pooled_n >= MIN_SUCCESS_CORRECT,
        'targeted': here,
        'c08': analyse_targeted.rate(c08_k, c08_n),  # type: ignore[attr-defined]
        'pooled': pooled,
        'threshold': MIN_SUCCESS_CORRECT,
    }


def gate_systematic(analysis: Mapping[str, object]) -> dict[str, object]:
    """G5: no unsafe cluster of disagreements; all disagreements listed for explanation."""
    disagreements = analysis['disagreements']
    assert isinstance(disagreements, list)
    unsafe = Counter(
        str(row['trial_id']).split('-')[1] + '/' + str(row['trial_id']).rsplit('-', 1)[-1]
        for row in disagreements
        if row['bench'] == 'success'
    )
    clusters = {key: count for key, count in unsafe.items() if count >= CLUSTER}
    directions = Counter(f'{row["v2"]}->{row["bench"]}' for row in disagreements)
    return {
        'passed': not unsafe,
        'unsafe_disagreements': dict(unsafe),
        'unsafe_clusters': clusters,
        'disagreements': len(disagreements),
        'directions': dict(directions),
    }


def gate_leakage(directory: Path) -> dict[str, object]:
    """G6: no evaluator field in a bench record; reference files kept apart."""
    leaked = []
    for line in (directory / 'sensing.jsonl').read_text(encoding='utf-8').splitlines():
        row = json.loads(line)
        found = EVALUATOR_FIELDS & set(row)
        if found:
            leaked.append({'trial_id': row['trial_id'], 'fields': sorted(found)})
    apart = (directory / 'offline' / 'evaluation_v2.jsonl').exists() and not (
        directory / 'evaluation_v2.jsonl'
    ).exists()
    return {
        'passed': not leaked and apart,
        'bench_records_with_evaluator_fields': leaked,
        'reference_files_apart': apart,
        'code': 'validate.run_trial calls the criterion with the bench observations and task '
        'events only; BenchMonitor subscribes the bench topics only '
        '(test_targeted_validation, test_retention_sensors)',
    }


def assess(directory: Path, c08_directory: Path) -> dict[str, object]:
    """Return the gate assessment of the targeted validation in ``directory``."""
    analysis = json.loads((directory / 'analysis.json').read_text(encoding='utf-8'))
    c08 = reconcile.reconcile(c08_directory)  # type: ignore[attr-defined]
    gates = {
        'G1_failures': gate_failures(analysis),
        'G2_false_success': gate_false_success(analysis),
        'G3_invalid_and_missing_data': gate_invalid_data(analysis),
        'G4_successes': gate_successes(analysis, c08),
        'G5_systematic': gate_systematic(analysis),
        'G6_leakage': gate_leakage(directory),
    }
    passed = all(gate['passed'] for gate in gates.values())
    return {
        'assessment': ASSESSMENT,
        'passed': passed,
        'decision': 'gates passed: authorisation may be proposed within the validated scope'
        if passed
        else 'not authorised: at least one gate failed',
        'gates': gates,
        'note': 'Experimental acceptance gates for this simulation experiment; not a safety '
        'certification and not evidence of real-world sensor accuracy.',
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Write authorisation_assessment.json next to the analysis and print the gates."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--c08', type=Path, required=True)
    args = parser.parse_args(argv)
    result = assess(args.directory, args.c08)
    path = args.directory / 'authorisation_assessment.json'
    path.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    gates = result['gates']
    assert isinstance(gates, dict)
    for name, gate in gates.items():
        print(f'{name}: {"PASS" if gate["passed"] else "FAIL"}')
    print(result['decision'])
    return 0


if __name__ == '__main__':
    sys.exit(main())

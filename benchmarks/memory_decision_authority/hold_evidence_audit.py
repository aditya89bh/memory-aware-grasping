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
Audit the holding-effort evidence of the adaptive tuning runs (06B C03).

Reads ``results/adaptive_grasping/tuning/<gripper>/<condition>/`` (each
condition one 60-trial development run of a seed configuration: one hold
effort, frozen or slow contact) and checks, per condition, whether its
trials could serve as memory evidence for choosing a holding effort:

- gripper and backend compatibility with the frozen adaptive configuration;
- object and task-context availability in the execution records;
- criterion v2 validity of the evaluations;
- initial effort consistency (the commanded grasp effort);
- holding-effort variation across the conditions;
- execution record completeness (application, evaluation and load
  records for every trial);
- trial provenance (configuration digest, software revision);
- comparability with the frozen adaptive configuration 1.0.0 (every
  parameter but the hold effort) and with the controller revision of the
  600-trial history.

Nothing is run and nothing is changed.

    python benchmarks/memory_decision_authority/hold_evidence_audit.py \
        --json results/memory_decision_authority/c03/hold_evidence_audit.json
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from collections.abc import Mapping, Sequence
import gzip
import json
from pathlib import Path
import subprocess
import sys
from typing import Any

import yaml

REPOSITORY = Path(__file__).resolve().parents[2]
TUNING = REPOSITORY / 'results/adaptive_grasping/tuning'
FROZEN = REPOSITORY / 'ros2_ws/src/grasping_control/config/adaptive_controllers.yaml'
COLLECTION = REPOSITORY / 'results/experience_collection/sim_supervised_v1'
CRITERION = 'evaluator-retention/2'
# Controller changes that affect closing and contact detection; the
# frozen history's collection ran after them (checked below).
CONTROLLER_FIXES = {
    'b81415e': 'start each adaptive closing command from fingers at rest',
    'd17010f': 'arm stall detection only after closing-direction motion',
    '6532af6': 'count a repeated joint state as missing only once one was due',
}
SIMILARITY_ATTRIBUTES = (
    'grip_width_m',
    'mass_kg',
    'friction',
    'shape',
    'expected_load_n',
    'expected_load_direction',
    'material',
)
# Minimum supporting trials per decision under every eligibility policy.
MIN_SUPPORTING = 3


def _jsonl(path: Path) -> list[dict[str, Any]]:
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt', encoding='utf-8') as stream:
        return [json.loads(line) for line in stream if line.strip()]


def _ancestor(older: str, newer: str) -> bool | None:
    try:
        result = subprocess.run(
            ['git', 'merge-base', '--is-ancestor', older, newer],
            cwd=REPOSITORY,
            capture_output=True,
            check=False,
        )
    except OSError:
        return None
    return {0: True, 1: False}.get(result.returncode)


def _controller(config: Mapping[str, Any], gripper: str) -> dict[str, Any]:
    (entry,) = [c for c in config['controllers'] if c['gripper'] == gripper]
    return dict(entry)


def _differences(a: Any, b: Any, path: str = '') -> list[str]:  # noqa: ANN401
    if isinstance(a, Mapping) and isinstance(b, Mapping):
        out = []
        for key in sorted(set(a) | set(b)):
            out += _differences(a.get(key), b.get(key), f'{path}.{key}' if path else key)
        return out
    return [] if a == b else [path]


def condition(directory: Path, frozen: Mapping[str, Any]) -> dict[str, Any]:
    """Return the audit of one tuning condition."""
    gripper = directory.parent.name
    run = json.loads((directory / 'run.json').read_text())
    config = yaml.safe_load((directory / 'config.yaml').read_text())
    seed = _controller(config, gripper)
    reference = _controller(frozen, gripper)
    records = _jsonl(directory / 'application.jsonl.gz')
    evaluations = _jsonl(directory / 'evaluation_v2.jsonl')
    loads = _jsonl(directory / 'load.jsonl')
    ids = {r['trial_id'] for r in records}
    grasp_efforts = Counter(
        c['requested']['effort']['value']
        for r in records
        for c in r['commands']
        if c['operation'] == 'grasp'
    )
    declared = Counter(
        tuple(sorted(k for k in r['task_context'] if k not in ('notes', 'trial_id')))
        for r in records
    )
    commits = Counter(str(r['run'].get('git_commit')) for r in records)
    commit = commits.most_common(1)[0][0]
    differences = [d for d in _differences(seed, reference) if d != 'hold.effort.value']
    classes = Counter(e['classification'] for e in evaluations)
    return {
        'gripper': gripper,
        'condition': directory.name,
        'config_version': run['description']['config_version'],
        'config_status': run['description']['config_status'],
        'config_sha256': run['description']['config_sha256'],
        'software_commit': commit,
        'scenario_set': run['scenario_set'],
        'support': run['support'],
        'retention_rule': run['retention_rule'],
        'hold_effort': seed['hold']['effort']['value'],
        'initial_effort': seed['contact']['effort']['value'],
        'commanded_grasp_efforts': {f'{k:g}': v for k, v in grasp_efforts.items()},
        'trials_planned': run['trials'],
        'application_records': len(records),
        'evaluations': len(evaluations),
        'load_records': len(loads),
        'records_complete': len(records) == len(evaluations) == len(loads) == run['trials']
        and ids == {e['trial_id'] for e in evaluations},
        'criterion_versions': sorted({e['rule_version'] for e in evaluations}),
        'classifications': dict(sorted(classes.items())),
        'invalid_evaluations': classes.get('invalid_evaluation', 0),
        'max_trials_per_task': max(Counter(e['trial_id'] for e in evaluations).values()),
        'repetitions': sorted({e['trial_id'].split('-')[-2] for e in evaluations}),
        'declared_context_keys': [list(k) for k in declared],
        # The weighted similarity attributes a memory query compares
        # (memory_selection.yaml): none is in a tuning record; only the
        # declared category is.
        'similarity_attributes_in_records': sorted(
            {a for k in declared for a in k} & set(SIMILARITY_ATTRIBUTES)
        ),
        'gripper_backend': sorted({(r['gripper_id'], r['backend_id']) for r in records}),
        'diagnostic_only': sorted({bool(r.get('diagnostic_only')) for r in records}),
        'differs_from_frozen_besides_hold': differences,
        'matches_frozen_besides_hold': not differences,
        'controller_fixes_after_run': {
            sha: what for sha, what in CONTROLLER_FIXES.items() if _ancestor(commit, sha)
        },
        'outcomes': {
            e['trial_id'].split(f'{gripper}-', 1)[1]: e['classification'] for e in evaluations
        },
    }


def audit() -> dict[str, Any]:
    """Return the audit of every tuning condition and the verdict per criterion."""
    frozen = yaml.safe_load(FROZEN.read_text())
    conditions = [
        condition(d, frozen)
        for d in sorted(p for p in TUNING.glob('*/*') if (p / 'run.json').exists())
    ]
    collection_commits = {
        g: json.loads((COLLECTION / g / 'run.json').read_text())['software']['commit']
        for g in ('franka_hand', 'robotiq_2f85')
    }
    grippers: dict[str, Any] = {}
    for gripper in sorted({c['gripper'] for c in conditions}):
        mine = [c for c in conditions if c['gripper'] == gripper]
        usable = [c for c in mine if c['matches_frozen_besides_hold']]
        per_context: dict[str, dict[str, str]] = defaultdict(dict)
        for c in usable:
            for task, outcome in c['outcomes'].items():
                per_context[task][f'{c["hold_effort"]:g}'] = outcome
        valid_per_context = Counter(
            sum(v not in ('invalid_evaluation',) for v in holds.values())
            for holds in per_context.values()
        )
        grippers[gripper] = {
            'conditions': [c['condition'] for c in mine],
            'matching_frozen_besides_hold': [c['condition'] for c in usable],
            'hold_levels_matching_frozen': sorted(c['hold_effort'] for c in usable),
            'initial_efforts': sorted({c['initial_effort'] for c in mine}),
            'contexts': len(per_context),
            'trials_per_context_and_hold': sorted({c['max_trials_per_task'] for c in usable}),
            'contexts_by_valid_hold_levels': dict(sorted(valid_per_context.items())),
            'retained_by_hold': {
                f'{c["hold_effort"]:g}': c['classifications'].get('retained', 0) for c in usable
            },
            'controller_fixes_after_tuning': sorted(
                {sha for c in mine for sha in c['controller_fixes_after_run']}
            ),
            'collection_commit': collection_commits[gripper],
            'collection_after_fixes': all(
                _ancestor(sha, collection_commits[gripper]) for sha in CONTROLLER_FIXES
            ),
        }
    return {
        'tuning': str(TUNING.relative_to(REPOSITORY)),
        'frozen_adaptive': str(FROZEN.relative_to(REPOSITORY)),
        'criterion': CRITERION,
        'min_supporting_per_decision': MIN_SUPPORTING,
        'conditions': conditions,
        'grippers': grippers,
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Print (and optionally write) the audit."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--json', type=Path, default=None)
    args = parser.parse_args(argv)
    result = audit()
    if args.json is not None:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    for c in result['conditions']:
        print(
            json.dumps(
                {k: v for k, v in c.items() if k not in ('outcomes', 'declared_context_keys')}
            )
        )
    print(json.dumps(result['grippers'], indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())

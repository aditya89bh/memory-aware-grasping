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
Build the holding-effort evidence index of the combined histories (06B step 3).

The holding-effort decision rests on **hold sweeps**: one development
context (gripper, object, load, repetition 0) at one initial effort,
executed at the three declared holding efforts (low, baseline, high:
20 / 30 / 40 N, 2.5 / 3.5 / 4.5 N*m). The levels come from three frozen
histories, read-only:

- baseline hold: the 600-trial collection
  (``results/experience_collection/sim_supervised_v1``), the trial at
  that initial effort (every trial there holds at the baseline);
- low hold: the holding-effort factorial
  (``sim_supervised_hold_v1``, controller 1.0.0);
- high hold: the re-collection under controller 1.1.0
  (``sim_supervised_hold_v2``). The factorial's own high-hold trials are
  **superseded** (section 10 of memory-decision-authority-results.md):
  listed in the audit, never members of a sweep.

The planned sweeps are the factorial's cells
(``experience_collection_hold_factorial.yaml``): the baseline initial
effort on every context (Stage A) and the outer initial efforts on
``down_10n`` (Stage B; the 600-trial history has both at the baseline
hold).

Rule ``hold-evidence-quality/1``: each level of a sweep has one status,
``success`` or ``failure`` (a valid criterion v2 label of a stored
experience **executed at its target hold**), ``not_at_target`` (the hold
rule stopped before the target), ``invalid_evaluation``, ``not_stored``
or ``not_attempted``. A sweep is complete when all three levels are
success or failure. The index (``memory-hold-evidence/1``) carries opaque
sweep ids and no scenario names; the audit names them, for people only.
Nothing is fabricated for a missing level and no history is changed.

    CONFIG=ros2_ws/src/grasping_control/config
    python benchmarks/memory_decision_authority/hold_evidence.py \
        --index $CONFIG/memory_hold_evidence_sim_supervised_v1.json \
        --audit results/memory_decision_authority/hold_evidence/audit.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterator, Mapping, Sequence
import gzip
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

from grasping_control.application.collection import load_collection_config
from grasping_control.memory.freeze import load_manifest
from grasping_control.memory.hold_evidence import RULE, SCHEMA, VALID

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
RESULTS = REPOSITORY / 'results' / 'experience_collection'
HISTORY = RESULTS / 'sim_supervised_v1'
FACTORIAL = RESULTS / 'sim_supervised_hold_v1'
RECOLLECTION = RESULTS / 'sim_supervised_hold_v2'
FACTORIAL_CONFIG = (
    REPOSITORY / 'ros2_ws/src/grasping_control/config/experience_collection_hold_factorial.yaml'
)
LEVELS = {'franka_hand': (20.0, 30.0, 40.0), 'robotiq_2f85': (2.5, 3.5, 4.5)}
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


def sweep_id(gripper: str, context: str, initial: float) -> str:
    """Return the opaque id of one hold sweep (no scenario name is recoverable from it)."""
    digest = hashlib.sha256(f'{RULE}|{gripper}|{context}|{initial:g}'.encode())
    return 'hold-sweep-' + digest.hexdigest()[:20]


def _trials(directory: Path) -> dict[str, dict[str, Any]]:
    """Return each planned trial's attempt, label and execution, by trial id."""
    attempted = {str(r['trial_id']) for r in _lines(directory / 'attempts.jsonl')}
    labels = {str(r['trial_id']): r for r in _lines(directory / 'labelling.jsonl')}
    executions = {}
    for record in _lines(directory / 'application.jsonl'):
        policy = record['policy']
        final = policy.get('final_effort')
        executions[str(record['trial_id'])] = (
            float(policy['initial_parameters']['hold_effort']),
            None if final is None else float(final),
        )
    return {
        t: {'attempted': t in attempted, 'label': labels.get(t), 'execution': executions.get(t)}
        for t in attempted | set(labels) | set(executions)
    }


def status_of(trial: Mapping[str, Any] | None) -> tuple[str, str | None]:
    """Return a planned level's status and its experience id (if one was stored)."""
    if trial is None or not trial['attempted']:
        return 'not_attempted', None
    label = trial['label']
    if label is None or label['status'] == 'rejected' or not label.get('experience_id'):
        return 'not_stored', None
    experience = str(label['experience_id'])
    if label['status'] == 'invalid_evaluation':
        return 'invalid_evaluation', experience
    execution = trial['execution']
    if execution is None:
        return 'not_stored', experience
    target, final = execution
    if final is None or abs(final - target) > TOLERANCE:
        return 'not_at_target', experience
    return ('success' if label['supervisory_outcome'] == 'success' else 'failure'), experience


def _database(directory: Path) -> dict[str, str]:
    manifest = load_manifest(directory / 'experience.sqlite')
    return {
        'collection': directory.relative_to(REPOSITORY).as_posix(),
        'sha256': str(manifest['sha256']),
    }


def build(
    history: Path = HISTORY,
    factorial: Path = FACTORIAL,
    recollection: Path = RECOLLECTION,
    config_path: Path = FACTORIAL_CONFIG,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Return the index and the audit of the combined histories."""
    config = load_collection_config(config_path)
    index: dict[str, Any] = {
        'schema': SCHEMA,
        'rule': RULE,
        'levels': {},
        'sources': {},
        'sweeps': {},
        'experiences': {},
    }
    audit: dict[str, Any] = {'rule': RULE, 'grippers': {}}
    for gripper, (low, base, high) in LEVELS.items():
        sources = {'baseline': history / gripper, 'low': factorial / gripper}
        sources['high'] = recollection / gripper
        if not all(d.is_dir() for d in sources.values()):
            continue
        grid = config.grippers[gripper]
        if grid.hold_baseline is None or abs(grid.hold_baseline - base) > TOLERANCE:
            raise ValueError(f'{gripper}: the factorial baseline hold is not {base:g}')
        trials = {role: _trials(d) for role, d in sources.items()}
        contexts = sorted({t.rsplit('-e', 1)[0] for t in trials['baseline']})
        index['levels'][gripper] = [low, base, high]
        index['sources'][gripper] = {
            'baseline': _database(sources['baseline']),
            'low': _database(sources['low']),
            'high': _database(sources['high']),
            'superseded': _database(factorial / gripper) | {'levels': [high]},
        }
        sweeps: dict[str, Any] = {}
        statuses: Counter[str] = Counter()
        for context in contexts:
            load = context.rsplit('-', 1)[1]
            for cell in grid.cells:
                if cell.loads is not None and load not in cell.loads:
                    continue
                for initial in cell.initial_efforts:
                    identifier = sweep_id(gripper, context, initial)
                    if identifier in index['sweeps']:
                        continue
                    levels: dict[str, str] = {}
                    for level, role, trial in (
                        (low, 'low', f'{context}-e{initial:g}-h{low:g}'),
                        (base, 'baseline', f'{context}-e{initial:g}'),
                        (high, 'high', f'{context}-e{initial:g}-h{high:g}'),
                    ):
                        status, experience = status_of(trials[role].get(trial))
                        levels[f'{level:g}'] = status
                        statuses[status] += 1
                        if experience is not None:
                            if experience in index['experiences']:
                                raise ValueError(f'{experience} belongs to two sweeps')
                            index['experiences'][experience] = [identifier, f'{level:g}', status]
                    complete = all(s in VALID for s in levels.values())
                    index['sweeps'][identifier] = {
                        'gripper': gripper,
                        'initial_effort': initial,
                        'levels': levels,
                    }
                    sweeps[identifier] = {
                        'context': context,
                        'initial_effort': initial,
                        'levels': levels,
                        'complete': complete,
                    }
        superseded = sorted(
            t for t in trials['low'] if t.endswith(f'-h{high:g}')
        )  # the factorial's high-hold trials
        audit['grippers'][gripper] = {
            'sweeps': len(sweeps),
            'complete': sum(s['complete'] for s in sweeps.values()),
            'by_initial_effort': {
                f'{e:g}': {
                    'sweeps': sum(s['initial_effort'] == e for s in sweeps.values()),
                    'complete': sum(
                        s['complete'] for s in sweeps.values() if s['initial_effort'] == e
                    ),
                }
                for e in sorted({s['initial_effort'] for s in sweeps.values()})
            },
            'level_statuses': dict(sorted(statuses.items())),
            'superseded_factorial_trials': len(superseded),
            'incomplete': {
                f'{s["context"]} e{s["initial_effort"]:g}': s['levels']
                for s in sweeps.values()
                if not s['complete']
            },
            'sweeps_by_context': {
                f'{s["context"]} e{s["initial_effort"]:g}': s['levels'] for s in sweeps.values()
            },
        }
    return index, audit


def main(argv: Sequence[str] | None = None) -> int:
    """Write the index and its audit."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--index', type=Path, required=True)
    parser.add_argument('--audit', type=Path, required=True)
    args = parser.parse_args(argv)
    index, audit = build()
    args.index.write_text(json.dumps(index, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    args.audit.parent.mkdir(parents=True, exist_ok=True)
    args.audit.write_text(json.dumps(audit, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    digest = hashlib.sha256(args.index.read_bytes()).hexdigest()
    summary = {
        g: {k: v for k, v in a.items() if k not in ('incomplete', 'sweeps_by_context')}
        for g, a in audit['grippers'].items()
    }
    print(json.dumps({'index_sha256': digest, 'grippers': summary}, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())

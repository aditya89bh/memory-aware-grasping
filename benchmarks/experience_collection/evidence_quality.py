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
Build the evidence-quality index of the frozen histories (06B C02).

Reads, for each gripper directory of a simulation-supervised collection,
the collection plan (``config/experience_collection_sim_supervised.yaml``
and the development scenarios: the planned five-effort sweeps), the
attempt records (``attempts.jsonl``) and the labelling records
(``labelling.jsonl``), and the frozen history read-only (to check that
every stored experience is accounted for). Writes the
``memory-evidence-quality/1`` index (rule ``evidence-quality/1``, see
``grasping_control.memory.evidence_quality``) with opaque sweep ids and
no scenario names, plus a separate audit report that does name the
scenarios (for people; never read by a decision).

Nothing is fabricated for a missing trial and no history is changed.

    CONFIG=ros2_ws/src/grasping_control/config
    python benchmarks/experience_collection/evidence_quality.py \
        results/experience_collection/sim_supervised_v1 \
        --index $CONFIG/memory_evidence_quality_sim_supervised_v1.json \
        --audit results/experience_collection/sim_supervised_v1/evidence_quality_v1_audit.json \
        --trace results/memory_aware_experiment/E1/comparative.json \
        --trace results/memory_aware_experiment/E2/comparative.json

Rule ``evidence-quality/2`` (06B step 3; ``--rule evidence-quality/2``)
also marks a validly labelled trial whose holding effort never reached
its target ``not_at_target``:

    python benchmarks/experience_collection/evidence_quality.py \
        results/experience_collection/sim_supervised_v1 --rule evidence-quality/2 \
        --index $CONFIG/memory_evidence_quality_sim_supervised_v2.json \
        --audit results/experience_collection/sim_supervised_v1/evidence_quality_v2_audit.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
import gzip
import hashlib
import importlib.util
import json
from pathlib import Path
import sqlite3
import sys
from typing import Any

from grasping_control.application.collection import load_collection_config
from grasping_control.memory.evidence_quality import RULE, RULE_2, RULES, SCHEMA

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
CONFIG = (
    REPOSITORY / 'ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml'
)
GRIPPERS = ('franka_hand', 'robotiq_2f85')


def _collect() -> Any:  # noqa: ANN401 (a module loaded by path)
    spec = importlib.util.spec_from_file_location('collection_runner', HERE / 'collect.py')
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]


def sweep_id(gripper: str, scenario_id: str) -> str:
    """Return the opaque id of one planned sweep (no scenario name is recoverable from it)."""
    digest = hashlib.sha256(f'evidence-quality/1|{gripper}|{scenario_id}'.encode())
    return 'sweep-' + digest.hexdigest()[:20]


def _stored_ids(database: Path) -> set[str]:
    connection = sqlite3.connect(f'file:{database}?mode=ro', uri=True)
    try:
        return {row[0] for row in connection.execute('SELECT experience_id FROM experiences')}
    finally:
        connection.close()


def status_of(attempted: bool, row: dict[str, Any] | None) -> str:
    """Return the status of one planned trial from its attempt and labelling records."""
    if row is None:
        return 'not_stored' if attempted else 'not_attempted'
    if row['status'] == 'labelled':
        return 'success' if row['supervisory_outcome'] == 'success' else 'failure'
    if row['status'] == 'invalid_evaluation':
        return 'invalid_evaluation'
    return 'not_stored'  # rejected: no stored experience for the trial


def _short_of_target(folder: Path) -> set[str]:
    """Return the trials whose holding effort never reached its target (rule 2)."""
    path = folder / 'application.jsonl'
    packed = path.with_name(path.name + '.gz')
    short = set()
    with (
        path.open(encoding='utf-8') if path.exists() else gzip.open(packed, 'rt', encoding='utf-8')
    ) as stream:
        for line in stream:
            if not line.strip():
                continue
            record = json.loads(line)
            policy = record['policy']
            target = float(policy['initial_parameters']['hold_effort'])
            final = policy.get('final_effort')
            if final is None or abs(float(final) - target) > 1e-9:
                short.add(str(record['trial_id']))
    return short


def build(directory: Path, rule: str = RULE) -> tuple[dict[str, Any], dict[str, Any]]:
    """
    Return the index and the audit report of a collection directory.

    Under ``evidence-quality/2`` a validly labelled trial whose holding effort
    never reached its target is ``not_at_target`` (neither success nor failure).
    """
    if rule not in RULES:
        raise ValueError(f'unknown rule {rule!r}')
    collect = _collect()
    config = load_collection_config(CONFIG)
    index: dict[str, Any] = {
        'schema': SCHEMA,
        'rule': rule,
        'sources': {},
        'sweeps': {},
        'experiences': {},
    }
    audit: dict[str, Any] = {'rule': rule, 'grippers': {}}
    for gripper in GRIPPERS:
        folder = directory / gripper
        if not folder.is_dir():
            continue
        planned = collect.planned_trials(config, gripper)
        attempts = {row['trial_id'] for row in _jsonl(folder / 'attempts.jsonl')}
        labelling = {row['trial_id']: row for row in _jsonl(folder / 'labelling.jsonl')}
        database = folder / 'experience.sqlite'
        stored = _stored_ids(database)
        short = _short_of_target(folder) if rule == RULE_2 else set()
        unplanned = sorted(set(labelling) - set(planned))
        if unplanned:
            raise ValueError(f'{gripper}: labelled trials outside the plan: {unplanned[:3]}')
        sweeps: dict[str, dict[str, Any]] = {}
        accounted: set[str] = set()
        for trial, scenario in sorted(planned.items()):
            effort = trial.rsplit('-e', 1)[1]
            row = labelling.get(trial)
            status = status_of(trial in attempts, row)
            if status in ('success', 'failure') and trial in short:
                status = 'not_at_target'
            sid = sweep_id(gripper, scenario.scenario_id)
            sweep = sweeps.setdefault(
                sid,
                {
                    'gripper': gripper,
                    'statuses': {},
                    'scenario': scenario.scenario_id,
                    'trials': {},
                },
            )
            sweep['statuses'][effort] = status
            sweep['trials'][effort] = trial
            experience = None if row is None else row.get('experience_id')
            if experience:
                if experience not in stored:
                    raise ValueError(f'{gripper}: {experience} is not in the frozen history')
                accounted.add(experience)
                index['experiences'][experience] = {'sweep': sid, 'status': status}
        if stored - accounted:
            raise ValueError(
                f'{gripper}: {len(stored - accounted)} stored experience(s) unplanned'
            )
        for sid, sweep in sweeps.items():
            sweep['complete'] = all(
                s in ('success', 'failure') for s in sweep['statuses'].values()
            )
            index['sweeps'][sid] = {
                'gripper': gripper,
                'statuses': dict(sorted(sweep['statuses'].items(), key=lambda i: float(i[0]))),
            }
        frozen = json.loads((folder / 'experience.sqlite.frozen.json').read_text())
        index['sources'][gripper] = {
            'collection_config_sha256': _sha256(CONFIG),
            'attempts_sha256': _sha256(folder / 'attempts.jsonl'),
            'labelling_sha256': _sha256(folder / 'labelling.jsonl'),
            'history_sha256': frozen['sha256'],
        }
        statuses = Counter(s for sw in sweeps.values() for s in sw['statuses'].values())
        experiences = [e for e in index['experiences'].values() if e['sweep'] in sweeps]
        incomplete = {sid: sw for sid, sw in sweeps.items() if not sw['complete']}
        audit['grippers'][gripper] = {
            'planned_trials': len(planned),
            'planned_sweeps': len(sweeps),
            'complete_sweeps': len(sweeps) - len(incomplete),
            'incomplete_sweeps': len(incomplete),
            'trial_statuses': dict(sorted(statuses.items())),
            'stored_experiences': len(experiences),
            'qualified_experiences': sum(
                e['status'] in ('success', 'failure') and sweeps[e['sweep']]['complete']
                for e in experiences
            ),
            'qualified_successes': sum(
                e['status'] == 'success' and sweeps[e['sweep']]['complete'] for e in experiences
            ),
            'excluded_successes_incomplete_sweep': sum(
                e['status'] == 'success' and not sweeps[e['sweep']]['complete']
                for e in experiences
            ),
            'incomplete': [
                {
                    'sweep': sid,
                    'scenario': sw['scenario'],
                    'statuses': sw['statuses'],
                    'trials': sw['trials'],
                }
                for sid, sw in sorted(incomplete.items(), key=lambda i: i[1]['scenario'])
            ],
        }
    index['sweeps'] = dict(sorted(index['sweeps'].items()))
    index['experiences'] = dict(sorted(index['experiences'].items()))
    return index, audit


def trace(index: dict[str, Any], comparative: Path) -> list[dict[str, Any]]:
    """
    Return, for each effort change a recorded comparison traced (06A), its fate under the rule.

    Reads only the recorded decisions' supporting experiences (no outcome,
    nothing re-run): a change stays only if at least three of its
    supporting experiences are qualified, since the retrieved top k is
    fixed before the eligibility gates.
    """
    data = json.loads(comparative.read_text(encoding='utf-8'))
    rows = []
    for gripper, summary in data['grippers'].items():
        for origin in summary['memory']['origins']:
            qualified = 0
            for item in origin['supporting']:
                entry = index['experiences'].get(item['experience_id'])
                if entry is None:
                    continue
                statuses = index['sweeps'][entry['sweep']]['statuses'].values()
                complete = all(s in ('success', 'failure') for s in statuses)
                qualified += complete and entry['status'] in ('success', 'failure')
            rows.append(
                {
                    'gripper': gripper,
                    'trial': origin['trial'],
                    'origin': origin['origin'],
                    'recommended_initial_effort': origin['initial_effort'],
                    'supporting': len(origin['supporting']),
                    'qualified_supporting': qualified,
                    'under_evidence_quality_1': 'memory' if qualified >= 3 else 'fallback',
                }
            )
    return rows


def main(argv: Sequence[str] | None = None) -> int:
    """Write the index and the audit report."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('directory', type=Path)
    parser.add_argument('--index', type=Path, required=True)
    parser.add_argument('--audit', type=Path, required=True)
    parser.add_argument(
        '--trace', type=Path, action='append', default=[], help='a 06A comparative.json'
    )
    parser.add_argument('--rule', choices=RULES, default=RULE)
    args = parser.parse_args(argv)
    index, audit = build(args.directory, args.rule)
    audit['traces'] = {str(path): trace(index, path) for path in args.trace}
    args.index.write_text(json.dumps(index, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    audit['index_sha256'] = _sha256(args.index)
    args.audit.write_text(json.dumps(audit, indent=1) + '\n', encoding='utf-8')
    for gripper, summary in audit['grippers'].items():
        print(gripper, json.dumps({k: v for k, v in summary.items() if k != 'incomplete'}))
    print('index sha256', audit['index_sha256'])
    return 0


if __name__ == '__main__':
    sys.exit(main())

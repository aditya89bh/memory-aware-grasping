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
Demonstrate the memory-aware decision on both grippers (05A C22).

    python scripts/demo_memory_aware_grasping.py --output /tmp/memory_demo

For each gripper the memory-aware advisor decides, before a grasp, the
initial parameters of the same declared task against two histories:

``recorded``
    The real experience store of the 04C recording run
    (results/experience_memory/recording_run/experiences.sql: 16 trials,
    database schema 2, migrated to the current schema on opening). No
    trial has a confirmed outcome (the application's outcome is unknown
    and no confirmation source exists), so memory must fall back to the
    frozen adaptive baseline. This is the realistic case.
``synthetic``
    Three LABELLED SYNTHETIC variants of that gripper's recorded adaptive
    trials: declared object and environment set to the task's, initial
    effort 10 % above the baseline, every other parameter the baseline's,
    each with a SYNTHETIC operator confirmation of success accepted only
    by this demo's explicit confirmation policy. It shows the decision
    activating. It is not evidence that the parameters work, or that
    memory improves anything.

Decision-level only (no simulation): the trials themselves run through
the memory-aware controller in the tests and the ROS 2 node. Writes
``summary.json`` and ``decisions.jsonl`` (every audit record).
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import sys
import tempfile

from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.selection import TaskContext
from grasping_control.attributes import ContextSource, ContextValue
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.confirmation import (
    Authentication,
    Confirmation,
    ConfirmationKind,
    ConfirmationPolicy,
    ConfirmedOutcome,
    GraspCausality,
    OutcomeCriterion,
)
from grasping_control.memory.context import environment_context, object_context
from grasping_control.memory.conversion import pre_grasp_context
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.experience import Experience, ParameterSet
from grasping_control.memory.history import finished_by
from grasping_control.memory.parameters import Baseline
from grasping_control.memory.selection_config import load_selection_config
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter

REPOSITORY = Path(__file__).resolve().parents[1]
PACKAGE = REPOSITORY / 'ros2_ws' / 'src' / 'grasping_control'
CONFIG = PACKAGE / 'config'
RECORDED = REPOSITORY / 'results' / 'experience_memory' / 'recording_run' / 'experiences.sql'
GRIPPERS = ('franka_hand', 'robotiq_2f85')
BACKEND = 'trajectory'
SYNTHETIC_NOTE = 'SYNTHETIC demo fixture; not an observation of any trial'
OPERATOR = 'operator:demo_synthetic'
# What the demo task declares (a task declaration, not simulator state).
TASK = {
    'trial_id': 'demo-trial',
    'object_category': 'medium',
    'object': {
        'shape': {'value': 'cylinder', 'unit': ''},
        'grip_width_m': {'value': 0.04, 'unit': 'm'},
        'mass_kg': {'value': 0.25, 'unit': 'kg'},
        'material': {'value': 'abs_plastic', 'unit': ''},
        'friction': {'value': 0.5, 'unit': '1', 'note': 'abs on silicone finger pads'},
    },
    'environment': {
        'expected_load_n': {'value': 10.0, 'unit': 'N'},
        'expected_load_direction': {'value': 'down', 'unit': ''},
    },
}
EXECUTION = {'execution': ContextValue(ContextSource.DECLARED, 'simulation')}
DAY_S = 86400.0


class Clock:
    """The synthetic store's clock: when each fixture is stored."""

    def __init__(self) -> None:
        """Start at the epoch."""
        self.now = 0.0

    def __call__(self) -> float:
        """Return the time set last."""
        return self.now


def recorded_store(path: Path, dump: Path = RECORDED) -> SqliteExperienceStore:
    """Restore the recording run's dump into ``path`` and open (migrate) it."""
    with sqlite3.connect(path) as connection:
        connection.executescript(dump.read_text(encoding='utf-8'))
    connection.close()
    return SqliteExperienceStore(path)


def synthetic_history(
    recorded: Sequence[Experience], baseline: Baseline, task: TaskContext
) -> list[tuple[Experience, Confirmation]]:
    """Return three labelled synthetic variants of recorded trials, each confirmed."""
    objects, environment = pre_grasp_context(task.to_record(), task.declarations(), EXECUTION)
    base = baseline.parameters
    assert base.initial_effort is not None
    effort = round(base.initial_effort * 1.1, 6)
    entries = []
    for number, source in enumerate(recorded[:3], start=1):
        started = (source.recorded_at or 0.0) + number * 60.0
        declared = {
            name: replace(objects.get(name), note=SYNTHETIC_NOTE)
            if objects.get(name).available
            else objects.get(name)
            for name in objects.names
        }
        declared['contact_aperture_m'] = source.object_context.get('contact_aperture_m')
        variant = replace(
            source,
            experience_id=f'exp-{number:032x}',
            trial_ref=f'trial-5e{number:022x}',
            recorded_at=started,
            object_context=object_context(**declared),
            environment_context=environment_context(
                **{n: environment.get(n) for n in environment.names}
            ),
            initial_parameters=ParameterSet(
                base.open_aperture_m,
                base.approach_speed,
                base.approach_until_margin_m,
                base.contact_speed,
                effort,
                hold_effort=base.hold_effort,
            ),
            execution=replace(source.execution, started_at=started, finished_at=started + 2.0),
            provenance=replace(
                source.provenance,
                values={**source.provenance.values, 'source_sha256': f'{number:064x}'},
            ),
        )
        finished = finished_by(variant)
        confirmation = Confirmation(
            trial_ref=variant.trial_ref,
            experience_id=variant.experience_id,
            kind=ConfirmationKind.OPERATOR,
            source_id=OPERATOR,
            authentication=Authentication.CONFIGURED,
            criterion=OutcomeCriterion(
                'held_through_transfer',
                'object_retention',
                'the object stayed in the gripper while the arm moved it (SYNTHETIC)',
            ),
            outcome=ConfirmedOutcome.SUCCESS,
            grasp_causality=GraspCausality.ESTABLISHED,
            reliability=Reliability.DIRECT,
            observed_at=finished + 15.0,
            received_at=finished + 30.0,
            synthetic=True,
            note=SYNTHETIC_NOTE,
        )
        entries.append((variant, confirmation))
    return entries


def decide(
    store: SqliteExperienceStore, gripper: str, task: TaskContext, decision_time: float
) -> dict[str, object]:
    """Return the advisor's audit record for ``task`` (recorded in the store)."""
    catalog = load_capabilities(
        CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml')
    )
    frozen = load_adaptive_config(catalog, CONFIG / 'adaptive_controllers.yaml', CONFIG)
    selection = load_selection_config(CONFIG / 'memory_selection.yaml')
    advisor = MemoryAdvisor(
        store,
        selection,
        frozen,
        gripper,
        BACKEND,
        EXECUTION,
        clock=lambda: decision_time,
        log=store,
    )
    return dict(advisor.advise(task).record())


def row(
    gripper: str, history: str, record: Mapping[str, object], stored: int
) -> dict[str, object]:
    """Return the summary of one decision."""
    parameters = record['parameters']
    baseline = record['baseline']
    eligibility = record['eligibility']
    assert isinstance(parameters, Mapping) and isinstance(baseline, Mapping)
    base = baseline['parameters']
    assert isinstance(base, Mapping)
    supporting = eligibility['supporting'] if isinstance(eligibility, Mapping) else 0
    reasons = record['reasons']
    assert isinstance(reasons, list)
    return {
        'gripper': gripper,
        'history': history,
        'experiences_stored': stored,
        'confirmed_successes_supporting': supporting,
        'source': record['source'],
        'decision_ref': record['decision_ref'],
        'experience_id': record['experience_id'],
        'baseline_initial_effort': base['initial_effort'],
        'initial_effort': parameters['initial_effort'],
        'effort_unit': parameters['effort_unit'],
        'reason': reasons[0],
    }


def run(output: Path, dump: Path = RECORDED) -> list[dict[str, object]]:
    """Run the demo into ``output``; return the summary rows."""
    output.mkdir(parents=True, exist_ok=True)
    task = TaskContext.from_mapping(TASK)
    rows: list[dict[str, object]] = []
    records: list[dict[str, object]] = []
    catalog = load_capabilities(
        CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml')
    )
    frozen = load_adaptive_config(catalog, CONFIG / 'adaptive_controllers.yaml', CONFIG)
    with tempfile.TemporaryDirectory() as scratch:
        for gripper in GRIPPERS:
            recorded = recorded_store(Path(scratch) / f'{gripper}-recorded.db', dump)
            mine = ExperienceFilter(gripper_id=gripper, backend_id=BACKEND)
            history = recorded.find(mine)
            latest = max(finished_by(e) for e in history)
            record = decide(recorded, gripper, task, latest + DAY_S)
            rows.append(row(gripper, 'recorded (UNKNOWN outcomes only)', record, len(history)))
            records.append({'history': 'recorded', **record})

            policy = ConfirmationPolicy(operators=frozenset({OPERATOR}), accept_synthetic=True)
            clock = Clock()
            synthetic = SqliteExperienceStore(
                Path(scratch) / f'{gripper}-synthetic.db', clock=clock, confirmation_policy=policy
            )
            adaptive = [e for e in history if e.execution.policy == 'adaptive']
            baseline = Baseline.of(frozen, gripper, BACKEND, task.object_category)
            entries = synthetic_history(adaptive, baseline, task)
            for experience, confirmation in entries:
                clock.now = finished_by(experience) + 5.0  # stored just after the trial
                synthetic.insert(experience)
                clock.now = confirmation.received_at + 1.0
                receipt = synthetic.submit_confirmation(confirmation)
                assert receipt.status.value == 'stored', receipt
            latest = max(finished_by(e) for e, _ in entries)
            record = decide(synthetic, gripper, task, latest + DAY_S)
            rows.append(row(gripper, 'SYNTHETIC confirmed (labelled fixture)', record, 3))
            records.append({'history': 'synthetic', **record})
            recorded.close()
            synthetic.close()
    summary = {
        'demo': 'memory-aware decision (05A C22)',
        'note': (
            'Synthetic histories are labelled fixtures with synthetic confirmations accepted only '
            'by the demo policy; they show the decision logic and are not evidence that any '
            'parameter works or that memory improves grasping.'
        ),
        'rows': rows,
    }
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    with (output / 'decisions.jsonl').open('w', encoding='utf-8') as stream:
        for record in records:
            stream.write(json.dumps(record, sort_keys=True) + '\n')
    return rows


def table(rows: Sequence[Mapping[str, object]]) -> str:
    """Return the rows as a text table."""
    lines = [
        'gripper | history | stored | supporting | source | initial effort (baseline) | reason'
    ]
    for r in rows:
        lines.append(
            f'{r["gripper"]} | {r["history"]} | {r["experiences_stored"]} | '
            f'{r["confirmed_successes_supporting"]} | {r["source"]} | '
            f'{r["initial_effort"]} ({r["baseline_initial_effort"]}) {r["effort_unit"]} | '
            f'{r["reason"]}'
        )
    lines.append('Synthetic rows are labelled fixtures: not evidence of improvement.')
    return '\n'.join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    """Run the demo and print the table."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--history', type=Path, default=RECORDED)
    arguments = parser.parse_args(argv)
    print(table(run(arguments.output, arguments.history)))
    return 0


if __name__ == '__main__':
    sys.exit(main())

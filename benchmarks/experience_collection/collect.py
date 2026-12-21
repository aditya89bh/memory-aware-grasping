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
Experience-history collection runner (05B C11).

**The full collection (600 trials) is not approved and is refused** unless
the collection configuration's status is ``approved``; a bounded
development run needs ``--limit``.

``run`` executes the declared collection (config/experience_collection.yaml,
grasping_control.application.collection) for one gripper: the frozen
adaptive controller the configuration declares (1.0.0; 1.1.0 for the
interval re-collection) with only the efforts set per trial from the grid,
in the declared seeded order, through the full ROS 2 and MuJoCo loop and
the 04B benchmark harness (benchmarks/adaptive_grasping, ``run_scenario``;
scenario set v2 development split, repetition 0, one launch per object).
Per gripper, in ``<output>/<gripper>/``:

- ``experience.sqlite``: the gripper's **own** experience database (no
  cross-gripper store). Each finished application record is converted and
  inserted after its trial; nothing else is written to it here.
- ``application.jsonl``: the application's trial records;
- ``evaluation_v2.jsonl``: criterion v2, a separate file that never
  reaches a database;
- with ``--bench-sensing`` (EXPERIMENTAL, off by default): the bench laser
  verdicts (``sensing.jsonl``) and, for success or failure verdicts,
  confirmation **candidates** from ``task:bench_laser_monitor``
  (``confirmations_bench.jsonl``). They are not ingested by ``run``.
- ``run.json``: the collection configuration and its SHA-256, the adaptive
  and memory configuration hashes, the task inputs' hash, the software
  revision (commit and whether the tree had changes), counts and problems.

Each trial's task context comes from the explicit task inputs
(task_inputs_v1.yaml): declared object and expected environment, never
the simulator, the evaluator or the scenario name. Trial ids are the
scenario id plus the effort (``...-e18``); the database stores only an
opaque reference.

``ingest`` is the **independent** confirmation path: it submits
confirmations from a file to one database under an explicit confirmation
policy file that names the authorised sources (none by default), stamps
their arrival time and records every receipt (accepted or refused, with
the reason) in ``ingestion.jsonl``. It refuses a frozen history.

Holding-effort factorial (06B follow-up): with a schema-2 configuration
(experience_collection_hold_factorial.yaml) each trial sets the initial
and the holding effort; trial ids end in ``-e<initial>-h<hold>``.

Simulation-supervised collection (05E C06-C08, ADR 0006): ``--config``
selects the collection configuration (default: the declared
experience_collection.yaml); experience_collection_sim_supervised.yaml is
approved. ``run`` **resumes** deterministically: a trial whose application
record is already in ``application.jsonl`` is never run again (no
duplicates, no selective reruns); every trial start is logged in
``attempts.jsonl`` first, so a trial that started but left no record (an
interrupted launch) is visible, and running it again is logged as a
replacement in ``run.json`` and ``runs.jsonl`` (one line per invocation).

``label`` runs the offline labelling process (offline-supervision/1,
labelling.py) on one gripper's directory once its run is over: it joins
``application.jsonl`` with ``evaluation_v2.jsonl``, verifies each pair
against the planned trials and the stored experience, stores the
supervisory labels and appends one audit row per trial to
``labelling.jsonl``. Only for a simulation-supervised configuration.

``freeze`` freezes one gripper's history once collection and ingestion
are over (grasping_control.memory.freeze, C12): a manifest with the
database hash, the collection configuration, the software revision, the
counts and outcome counts per effort and the confirmation sources and
arrival times; the file becomes read-only and receives nothing more.

    ROS_DOMAIN_ID=87 python benchmarks/experience_collection/collect.py run \
        --gripper franka_hand --limit 10 --output results/experience_collection/dev
    python benchmarks/experience_collection/collect.py label \
        --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml \
        --directory results/.../franka_hand
    python benchmarks/experience_collection/collect.py ingest \
        --database results/.../franka_hand/experience.sqlite \
        --confirmations results/.../franka_hand/confirmations_bench.jsonl \
        --policy confirmation_policy.yaml
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Callable, Mapping, Sequence
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time
from types import ModuleType
import zlib

from grasping_control.application.adaptive_config import AdaptiveConfig, load_adaptive_config
from grasping_control.application.collection import (
    check,
    CollectionConfig,
    CollectionTrial,
    default_path,
    load_collection_config,
    plan,
    SIM_SUPERVISED,
    with_efforts,
    with_initial_effort,
)
from grasping_control.application.policy import ADAPTIVE
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.attributes import ContextSource, ContextValue
from grasping_control.capabilities import load_capabilities
from grasping_control.memory import freeze, ingestion
from grasping_control.memory.confirmation import (
    Authentication,
    Confirmation,
    ConfirmationKind,
    ConfirmedOutcome,
    GraspCausality,
    OutcomeCriterion,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.selection_config import load_selection_config
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_simulation import scenes
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, V2_FILE
import rclpy

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]


def _module(name: str, path: Path) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


task_inputs = _module('collection_task_inputs', HERE / 'task_inputs.py')
validate = _module(
    'outcome_validate', REPOSITORY / 'benchmarks' / 'outcome_sensing' / 'validate.py'
)
bench = validate.bench
retention = validate.retention
labelling = _module('offline_labelling', HERE / 'labelling.py')

RUNNER = 'experience-collection-runner/1'
BENCH_SOURCE = 'task:bench_laser_monitor'
BENCH_CRITERION = OutcomeCriterion(
    identifier='bench_laser_retention',
    quantity='object_retention',
    description=(
        'bench laser displacement sensors, criterion bench-laser-retention/1: the object '
        'stayed within 5 mm of its rest position along both beams from support removal '
        'to the end of the post-load period (EXPERIMENTAL, not approved)'
    ),
)
SENSING_SEED = 5111


def development_scenarios(gripper: str, repetitions: Sequence[int]) -> list[Scenario]:
    """Return the gripper's development scenarios of ``repetitions``, in file order."""
    return [
        s
        for s in load_scenarios(V2_FILE).scenarios('development')
        if s.gripper == gripper and s.repetition in repetitions
    ]


def trial_id(scenario: Scenario, effort: float, hold: float | None = None) -> str:
    """Return the collection trial id: the scenario's, the effort and any planned hold."""
    identifier = f'{retention.trial_id(scenario)}-e{effort:g}'
    return identifier if hold is None else f'{identifier}-h{hold:g}'


def software_revision() -> dict[str, object]:
    """Return the commit and whether the working tree differed from it."""

    def git(*args: str) -> str:
        try:
            return subprocess.run(
                ['git', *args], cwd=REPOSITORY, capture_output=True, text=True, check=True
            ).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            return 'unknown'

    status = git('status', '--porcelain', '--untracked-files=no')
    return {'commit': git('rev-parse', 'HEAD'), 'tree_modified': bool(status)}


def bench_confirmation(
    record: Mapping[str, object], outcome: str, observed_at: float
) -> dict[str, object]:
    """Return a confirmation candidate of the bench monitor (arrival set at ingestion)."""
    experience = convert(record)
    confirmation = Confirmation(
        trial_ref=experience.trial_ref,
        experience_id=experience.experience_id,
        kind=ConfirmationKind.TASK_LEVEL,
        source_id=BENCH_SOURCE,
        authentication=Authentication.CONFIGURED,
        criterion=BENCH_CRITERION,
        outcome=ConfirmedOutcome(outcome),
        grasp_causality=GraspCausality.ESTABLISHED,
        reliability=Reliability.DIRECT,
        observed_at=observed_at,
        received_at=observed_at,
        synthetic=False,
        note='EXPERIMENTAL bench laser monitor; not an approved source',
    )
    return confirmation.to_dict()


def planned_trials(config: CollectionConfig, gripper: str) -> dict[str, Scenario]:
    """Return the collection's planned trial ids of ``gripper``, each with its scenario."""
    scenarios = {s.scenario_id: s for s in development_scenarios(gripper, config.repetitions)}
    return {
        trial_id(scenarios[t.scenario_id], t.initial_effort, t.hold_effort): scenarios[
            t.scenario_id
        ]
        for t in plan(config, {gripper: list(scenarios)})
    }


def _trial_ids(path: Path) -> list[str]:
    if not path.exists():
        return []
    return [
        str(json.loads(line)['trial_id'])
        for line in path.read_text(encoding='utf-8').splitlines()
        if line.strip()
    ]


def run(
    gripper: str,
    output: Path,
    limit: int | None,
    bench_sensing: bool,
    log: Callable[[str], object] = print,
    config_path: Path | None = None,
) -> dict[str, object]:
    """Run (or resume) the collection, or its first ``limit`` trials, for one gripper."""
    catalog = load_capabilities()
    config = load_collection_config(config_path)
    # The adaptive configuration the collection declares (check() compares
    # its version and SHA-256): adaptive_controllers.yaml 1.0.0 for every
    # collection before the interval fix, 1.1.0 for the re-collection.
    adaptive_path = default_path(config.configuration)
    adaptive = load_adaptive_config(catalog, adaptive_path)
    selection = load_selection_config()
    band = float(selection.eligibility['initial_effort_band'])
    problems = check(config, adaptive, band)
    if problems:
        raise SystemExit('the collection does not match the frozen policy: ' + '; '.join(problems))
    if gripper not in config.grippers:
        raise SystemExit(f'{gripper} has no collection grid')
    if limit is None and config.status != 'approved':
        raise SystemExit(
            f'the full collection is {config.status!r}, not approved: '
            'pass --limit for a bounded development run'
        )
    scenarios = {s.scenario_id: s for s in development_scenarios(gripper, config.repetitions)}
    trials = plan(config, {gripper: list(scenarios)})
    full = len(trials)
    trials = trials[:limit] if limit is not None else trials
    inputs = task_inputs.load_task_inputs()
    directory = output / gripper
    directory.mkdir(parents=True, exist_ok=True)
    # Resume: a recorded trial never runs again; a started one without a
    # record is run again and logged as a replacement.
    recorded = _trial_ids(directory / 'application.jsonl')
    duplicates = sorted({t for t in recorded if recorded.count(t) > 1})
    if duplicates:
        raise SystemExit(f'duplicate application records already present: {duplicates}')
    started = set(_trial_ids(directory / 'attempts.jsonl'))
    identifiers = {
        t.index: trial_id(scenarios[t.scenario_id], t.initial_effort, t.hold_effort)
        for t in trials
    }
    skipped = [t for t in trials if identifiers[t.index] in recorded]
    trials = [t for t in trials if identifiers[t.index] not in recorded]
    replacements = [identifiers[t.index] for t in trials if identifiers[t.index] in started]
    if skipped:
        log(f'resuming: {len(skipped)} trials already recorded, {len(trials)} to run')
    for identifier in replacements:
        log(f'{identifier}: started before without a record; running it again (replacement)')
    metadata = run_metadata(
        [Path(V2_FILE), adaptive_path, Path(config.source), Path(inputs.source)],
        seed=config.order_seed,
        repository=REPOSITORY,
        extra={
            'harness': 'benchmarks/experience_collection/collect.py',
            'runner': RUNNER,
            'role': 'application',
        },
    )
    recorder = TrialRecorder(directory / 'application.jsonl', metadata)
    store = SqliteExperienceStore(directory / 'experience.sqlite')
    experiences = ExperienceRecorder(
        store, {'execution': ContextValue(ContextSource.DECLARED, 'simulation')}, log
    )
    scenario_set = load_scenarios(V2_FILE)
    groups: list[list[CollectionTrial]] = []
    for trial in trials:
        if (
            groups
            and scenarios[groups[-1][-1].scenario_id].object_name
            == scenarios[trial.scenario_id].object_name
        ):
            groups[-1].append(trial)
        else:
            groups.append([trial])
    statuses: Counter[str] = Counter()
    run_problems: list[str] = []
    launches: list[dict[str, object]] = []
    rclpy.init()
    try:
        for group in groups:
            pending = list(group)
            object_name = scenarios[pending[0].scenario_id].object_name
            while pending:
                seed = zlib.crc32(
                    f'{SENSING_SEED}:{gripper}:{object_name}:{len(launches)}'.encode()
                )
                launches.append(
                    {'object': object_name, 'sensing_seed': seed if bench_sensing else None}
                )
                arguments = (
                    ['experimental_sensing:=true', f'sensing_seed:={seed}']
                    if bench_sensing
                    else []
                )
                with retention.simulation(
                    gripper, object_name, directory / 'launch.log', 'anchored', arguments
                ):
                    roles = bench.start_roles(gripper, object_name, ADAPTIVE, adaptive_path)
                    base = roles.policy
                    monitor = validate.BenchMonitor(gripper) if bench_sensing else None
                    if monitor is not None:
                        monitor.wait_ready(len(validate.sensor_specs(gripper)))
                    try:
                        while pending:
                            planned = pending.pop(0)
                            _append(
                                directory / 'attempts.jsonl',
                                {
                                    'trial_id': identifiers[planned.index],
                                    'index': planned.index,
                                    'started_wall': time.time(),
                                    'launch': len(launches),
                                    'replacement': identifiers[planned.index] in replacements,
                                },
                            )
                            problem, status = run_trial(
                                roles,
                                base,
                                monitor,
                                planned,
                                scenarios[planned.scenario_id],
                                scenario_set,
                                adaptive,
                                inputs,
                                recorder,
                                experiences,
                                directory,
                                log,
                            )
                            statuses[status] += 1
                            if problem:
                                run_problems.append(problem)
                                break
                    finally:
                        if monitor is not None:
                            monitor.close()
                        roles.close()
    finally:
        rclpy.utilities.try_shutdown()
        store.close()
    summary: dict[str, object] = {
        'runner': RUNNER,
        'gripper': gripper,
        'collection': config.to_record(),
        'adaptive': {'version': adaptive.version, 'sha256': adaptive.sha256},
        'memory_selection': {'version': selection.version, 'sha256': selection.sha256},
        'task_inputs': {'version': inputs.version, 'sha256': inputs.sha256},
        'software': software_revision(),
        'metadata': metadata,
        'planned_full': full,
        'trials': len(trials),
        'already_recorded': len(skipped),
        'replacements': replacements,
        'limited': limit is not None,
        'bench_sensing': bench_sensing,
        'recording_statuses': dict(statuses),
        'launches': launches,
        'problems': run_problems,
        'database': str(directory / 'experience.sqlite'),
    }
    (directory / 'run.json').write_text(json.dumps(summary, indent=2, default=str) + '\n')
    _append(directory / 'runs.jsonl', json.loads(json.dumps(summary, default=str)))
    return summary


def label(config_path: Path, directory: Path) -> dict[str, object]:
    """Run the offline labelling process on one gripper's collection directory."""
    config = load_collection_config(config_path)
    if config.mode != SIM_SUPERVISED or config.supervision is None:
        raise SystemExit('labelling needs a simulation-supervised collection configuration')
    if config.supervision['process'] != labelling.PIPELINE:
        raise SystemExit(f'the configuration names {config.supervision["process"]}')
    summary = json.loads((directory / 'run.json').read_text(encoding='utf-8'))
    gripper = str(summary['gripper'])
    if summary['collection']['sha256'] != config.sha256:
        raise SystemExit('the run used another collection configuration')
    revision = software_revision()
    expected = labelling.Expectation(
        gripper=gripper,
        adaptive_config_sha256=config.configuration_sha256,
        planned={k: s.object_name for k, s in planned_trials(config, gripper).items()},
        provenance={
            'labelling_config_version': f'{config.mode}/{config.version}',
            'labelling_config_sha256': config.sha256,
            'collection_config_sha256': config.sha256,
            'software_revision': str(revision['commit'])
            + ('+modified' if revision['tree_modified'] else ''),
        },
    )
    try:
        report = labelling.label_files(
            directory / 'experience.sqlite',
            directory / 'application.jsonl',
            directory / 'evaluation_v2.jsonl',
            expected,
            directory / 'labelling.jsonl',
        )
    except labelling.LabellingError as error:
        raise SystemExit(str(error)) from error
    return {
        'database': report.database,
        'process': labelling.PIPELINE,
        'counts': report.counts,
        'rejections': report.rejections,
    }


def run_trial(
    roles: object,
    base: object,
    monitor: object,
    planned: CollectionTrial,
    scenario: Scenario,
    scenario_set: object,
    adaptive: AdaptiveConfig,
    inputs: object,
    recorder: TrialRecorder,
    experiences: ExperienceRecorder,
    directory: Path,
    log: Callable[[str], object],
) -> tuple[str, str]:
    """Run one collection trial; return (problem, recording status)."""
    gripper = scenario.gripper
    effort, hold = planned.initial_effort, planned.hold_effort
    roles.policy = base.with_config(  # type: ignore[attr-defined]
        with_initial_effort(adaptive, gripper, effort)
        if hold is None
        else with_efforts(adaptive, gripper, effort, hold)
    )
    identifier = trial_id(scenario, effort, hold)
    width = scenes.find_object(scenario.object_name).width
    context = inputs.context(  # type: ignore[attr-defined]
        identifier,
        scenario.object_name,
        scenario.load.name,
        retention.declared_category(width) or None,
    )
    criteria = retention.criteria_v2_of(scenario_set, scenario)
    events: dict[str, float] = {}
    trial, evaluation, load_row, problem = bench.run_scenario(
        roles, scenario, criteria, events, context
    )
    line = recorder.write(trial)
    report = experiences.record(line)
    # Evaluation data: its own file, never the experience database.
    _append(directory / 'evaluation_v2.jsonl', json.loads(evaluation.to_json()))
    _append(directory / 'load.jsonl', {**load_row, 'release_problem': problem})
    verdict = ''
    if monitor is not None:
        verdict = _bench_verdict(monitor, events, gripper, identifier, line, directory)
    log(
        f'#{planned.index} {identifier}: effort {effort:g}'
        + ('' if hold is None else f', hold {hold:g}')
        + f', recorded {report.status}'
        + (f', bench {verdict}' if verdict else '')
        + (f'; {problem}' if problem else '')
    )
    return (f'{identifier}: {problem}' if problem else ''), report.status


def _bench_verdict(
    monitor: object,
    events: dict[str, float],
    gripper: str,
    identifier: str,
    record: Mapping[str, object],
    directory: Path,
) -> str:
    """Assess the trial with the bench lasers; write a candidate for success or failure."""
    specs = validate.sensor_specs(gripper)
    deadline = time.monotonic() + validate.SENSOR_WAIT_S
    while not monitor.covered_until(  # type: ignore[attr-defined]
        events['trial_end'], len(specs)
    ):
        if time.monotonic() > deadline:
            break
        time.sleep(0.01)
    margin = validate.EVENT_MARGIN_S
    received = monitor.between(  # type: ignore[attr-defined]
        events['reference_start'] - margin, events['trial_end'] + margin
    )
    monitor.forget_before(events['trial_end'])  # type: ignore[attr-defined]
    assessment = validate.assess(
        [o for _, o in received],
        validate.TaskEvents(**events),
        specs,
    )
    outcome = str(assessment.outcome.value)
    _append(
        directory / 'sensing.jsonl',
        {'trial_id': identifier, 'events': events, 'assessment': assessment.to_record()},
    )
    if outcome in ('success', 'failure'):
        _append(
            directory / 'confirmations_bench.jsonl',
            bench_confirmation(record, outcome, time.time()),
        )
    return outcome


def _append(path: Path, row: Mapping[str, object]) -> None:
    with path.open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(row, sort_keys=True) + '\n')


def ingest(database: Path, confirmations: Path, policy_file: Path | None) -> dict[str, object]:
    """Submit the confirmations of a file to ``database``; record every receipt."""
    try:
        policy = ingestion.load_policy(policy_file) if policy_file is not None else None
        report = ingestion.ingest(database, ingestion.read_confirmations(confirmations), policy)
    except ingestion.IngestionError as error:
        raise SystemExit(str(error)) from error
    return {'database': report.database, 'policy': report.policy, 'receipts': report.receipts}


def freeze_history(database: Path, config_path: Path | None = None) -> dict[str, object]:
    """Freeze a collected history (C12): manifest beside it, file read-only."""
    config = load_collection_config(config_path)
    try:
        manifest = freeze.freeze(database, config.to_record(), software_revision())
    except freeze.FrozenHistoryError as error:
        raise SystemExit(str(error)) from error
    return {
        'database': str(database),
        'sha256': manifest['sha256'],
        'summary': manifest['summary'],
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Run the collection or ingest confirmations."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    commands = parser.add_subparsers(dest='command', required=True)
    running = commands.add_parser('run')
    running.add_argument('--gripper', required=True)
    running.add_argument('--output', type=Path, required=True)
    running.add_argument('--limit', type=int, default=None)
    running.add_argument('--bench-sensing', action='store_true')
    running.add_argument('--config', type=Path, default=None)
    labelling_command = commands.add_parser('label')
    labelling_command.add_argument('--config', type=Path, required=True)
    labelling_command.add_argument('--directory', type=Path, required=True)
    ingesting = commands.add_parser('ingest')
    ingesting.add_argument('--database', type=Path, required=True)
    ingesting.add_argument('--confirmations', type=Path, required=True)
    ingesting.add_argument('--policy', type=Path, default=None)
    freezing = commands.add_parser('freeze')
    freezing.add_argument('--database', type=Path, required=True)
    freezing.add_argument('--config', type=Path, default=None)
    args = parser.parse_args(argv)
    if args.command == 'freeze':
        print(json.dumps(freeze_history(args.database, args.config), indent=1))
    elif args.command == 'run':
        summary = run(
            args.gripper, args.output, args.limit, args.bench_sensing, config_path=args.config
        )
        print(
            json.dumps(
                {
                    k: summary[k]
                    for k in ('trials', 'already_recorded', 'recording_statuses', 'problems')
                }
            )
        )
    elif args.command == 'label':
        print(json.dumps(label(args.config, args.directory), indent=1))
    else:
        print(json.dumps(ingest(args.database, args.confirmations, args.policy)))
    return 0


if __name__ == '__main__':
    sys.exit(main())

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
Adaptive grasping benchmark: a policy against scenario set v2, load during the window.

Full ROS 2 and MuJoCo loop (authoritative), scenario set v2
(experimental_scenarios_v2.yaml, anchored support) and retention
criterion v2, development and validation splits only (the reserved split
is never run). One launch per gripper and object
(gripper_control.launch.py ... evaluator_tools:=true support:=anchored).

**Application** (``adaptive_application`` node): the chosen policy on a
gripper session over the gateway:

- ``adaptive``: grasping_control.application.adaptive with the adaptive
  configuration (``--config``), its adjustments through the gateway;
- ``conventional``: the frozen conventional controller, unchanged
  (conventional_profiles.yaml 0.3.0);
- ``memory_aware`` (05B C14): the frozen adaptive controller with a
  pre-grasp memory advisor (grasping_control.application.memory_aware)
  reading a **frozen** experience history (``--history``, one gripper's
  database frozen by grasping_control.memory.freeze, verified against its
  manifest and opened read-only) with the memory selection configuration
  (``--memory-config``, default memory_selection.yaml). Its decisions are
  recorded in ``memory_decisions.jsonl``, never in the history. It needs
  explicit task inputs (``--task-inputs``): the declared object and
  environment the advisor compares, never the simulator's. With
  ``--eligibility-policy`` (05F C12) the advisor decides under that
  versioned policy (memory_eligibility_sim_supervised.yaml:
  memory-eligibility/2+sim-supervised, which also counts the history's
  valid offline supervisory labels of past trials); without it, under
  memory-eligibility/1.

- ``adaptive_matched_fixed`` (05B C15): the frozen adaptive controller
  with one initial effort per gripper, chosen once before any trial from
  the same frozen history (``--history``) by the declared rule of
  grasping_control.memory.matched (comparator
  ``adaptive-matched-fixed-comparator/1``) among the collection grid;
  no object context; the choice is recorded in ``matched_choice.json``.

The four are independently selectable; conventional and adaptive run
exactly as before unless ``--task-inputs`` is given, which then only adds
the declared object and environment to their task context (they do not
read it).

**Evaluator** (``adaptive_evaluator`` node): places the object, then, once
the application's grasp command has ended (read from the application's
session by this harness; nothing flows back), waits ``LOAD_DELAY_S`` of
simulation time, removes the support and applies the scenario's load for
the retention window as a **segmented load** (C10), so that the
controller's observation window and its adjustments overlap the load.
It classifies with criterion v2 as benchmarks/ros_retention does.

These conditions differ from the historical conventional baseline
(results/ros_retention/v2_development_validation: the load started after
the controller's trial, as one continuous wrench). That baseline is kept
unchanged; the conventional policy run here is a separately versioned
comparator (``COMPARATOR``) under the same conditions as the adaptive
policy: same observations, limits, scenario context, budgets and load.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=81 python benchmarks/adaptive_grasping/benchmark.py \
        --policy adaptive --split development --output results/adaptive_grasping/x

Results: application.jsonl (the policy's trial records), evaluation_v2.jsonl,
load.jsonl (segmented load and trigger timing), run.json. With
``--experience-db``, each finished application record is also stored as an
experience (grasping_control.memory; off by default): after the trial, from
the application record only, never from the evaluation.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass
import importlib.util
import json
import os
from pathlib import Path
import sys
import threading
import time

from grasping_control.application.adaptive import AdaptiveController
from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.collection import load_collection_config, with_initial_effort
from grasping_control.application.conventional import ConventionalController
from grasping_control.application.grippers import create_session
from grasping_control.application.memory_aware import MemoryAwareController
from grasping_control.application.node import wait_until_ready
from grasping_control.application.policy import (
    ADAPTIVE,
    CONVENTIONAL,
    GraspPolicy,
    MEMORY_AWARE,
    PolicyTrial,
)
from grasping_control.application.profiles import load_profiles
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GripperSession
from grasping_control.capabilities import load_capabilities
from grasping_control.memory import matched
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.context import ContextSource, ContextValue
from grasping_control.memory.eligibility_policy import EligibilityPolicy, load_eligibility_policy
from grasping_control.memory.evidence_quality import EvidenceQualityIndex
from grasping_control.memory.freeze import FrozenHistory, open_frozen
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.selection_config import load_selection_config, SelectionConfig
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.sensing.calibration import load_calibrations
from grasping_simulation import evaluation as ev
from grasping_simulation import scenes
from grasping_simulation.evaluation import EvaluationRecordV2, RetentionCriteriaV2
from grasping_simulation.experimental_scenarios import (
    load_scenarios,
    Scenario,
    ScenarioSet,
    V2_FILE,
)
from grasping_simulation.ros_evaluation import RosEvaluator, SegmentedLoadRecord
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import try_shutdown

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
_SPEC = importlib.util.spec_from_file_location(
    'ros_retention_measure', REPOSITORY / 'benchmarks' / 'ros_retention' / 'measure.py'
)
assert _SPEC is not None and _SPEC.loader is not None
retention = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = retention
_SPEC.loader.exec_module(retention)
_INPUTS_SPEC = importlib.util.spec_from_file_location(
    'collection_task_inputs',
    REPOSITORY / 'benchmarks' / 'experience_collection' / 'task_inputs.py',
)
assert _INPUTS_SPEC is not None and _INPUTS_SPEC.loader is not None
task_inputs = importlib.util.module_from_spec(_INPUTS_SPEC)
sys.modules[_INPUTS_SPEC.name] = task_inputs
_INPUTS_SPEC.loader.exec_module(task_inputs)

MATCHED = 'adaptive_matched_fixed'
POLICIES = (CONVENTIONAL, ADAPTIVE, MATCHED, MEMORY_AWARE)
READS_HISTORY = (MATCHED, MEMORY_AWARE)
DEPLOYMENT = {'execution': ContextValue(ContextSource.DECLARED, 'simulation')}
COMPARATOR = 'conventional-concurrent-load-comparator/1'
BENCHMARK = 'adaptive-grasping-benchmark/1'
BACKEND = 'trajectory'
SPLITS = ('development', 'validation')
LOAD_DELAY_S = 0.2  # simulation time from the end of the grasp command to the load
LOAD_SEGMENT_S = 0.05
TRIGGER_TIMEOUT_S = 30.0
TRIAL_TIMEOUT_S = 60.0
CONFIG_DIR = REPOSITORY / 'ros2_ws' / 'src' / 'grasping_control' / 'config'
DEFAULT_ADAPTIVE_CONFIG = CONFIG_DIR / 'adaptive_controllers.yaml'


class JsonlDecisionLog:
    """
    Memory decisions of an evaluation run: a file of their own, never the history.

    With ``audit`` (the run's evaluation database), each decision is also
    stored there before it is used, so that the trial's experience can be
    linked to it (protocol section 8); the history never receives either.
    """

    def __init__(self, path: Path, audit: SqliteExperienceStore | None = None) -> None:
        """Append to ``path`` (and store in ``audit``)."""
        self.path = path
        self.audit = audit
        self._seen: set[str] = set()

    def record_decision(self, record: Mapping[str, object]) -> bool:
        """Append the decision's audit record; return whether it was new."""
        reference = str(record.get('decision_ref', ''))
        if reference in self._seen:
            return False
        self._seen.add(reference)
        with self.path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, sort_keys=True, default=str) + '\n')
        if self.audit is not None:
            self.audit.record_decision(record)
        return True


@dataclass
class Memory:
    """What the memory-aware policy reads: a frozen history, read-only."""

    history: FrozenHistory
    selection: SelectionConfig
    decisions: JsonlDecisionLog
    policy: EligibilityPolicy | None = None  # None: memory-eligibility/1
    # 06B step 3: the frozen histories of the holding-effort decision.
    hold_sources: tuple[FrozenHistory, ...] = ()

    @classmethod
    def open(
        cls,
        history: Path,
        selection: Path | None,
        decisions: Path,
        audit: SqliteExperienceStore | None = None,
        policy: Path | None = None,
        hold_histories: Sequence[Path] = (),
    ) -> Memory:
        """
        Verify and open ``history`` read-only; refuse an unfrozen one.

        ``hold_histories`` are the further frozen histories of the
        holding-effort decision (06B step 3); ``history`` is always one of
        its sources. They are used only with a selection that declares a
        holding-effort rule and a policy carrying a hold index.
        """
        config = load_selection_config(selection)
        eligibility = None if policy is None else load_eligibility_policy(policy)
        if eligibility is not None:
            eligibility.check(config)  # the policy pins its selection configuration
        if hold_histories and (
            config.hold is None or eligibility is None or eligibility.hold is None
        ):
            raise SystemExit('hold histories need a holding-effort rule and a hold index')
        if config.hold is not None and not hold_histories:
            raise SystemExit('the holding-effort rule needs its hold histories (--hold-history)')
        gripper = _history_gripper(history)
        if any(_history_gripper(h) != gripper for h in hold_histories):
            raise SystemExit('a hold history serves only its own gripper')
        main = open_frozen(history)
        holds = tuple(open_frozen(h) for h in hold_histories)
        return cls(
            main,
            config,
            JsonlDecisionLog(decisions, audit),
            eligibility,
            (main, *holds) if holds else (),
        )

    def close(self) -> None:
        """Close every frozen view."""
        self.history.close()
        for view in self.hold_sources[1:]:
            view.close()

    def record(self) -> dict[str, object]:
        """Return the run's provenance of the memory."""
        return {
            'history_sha256': self.history.sha256,
            'history_manifest': {
                k: self.history.manifest.get(k)
                for k in ('schema', 'database', 'collection', 'software_revision', 'frozen_at')
            },
            'selection': self.selection.identity(),
            'eligibility_policy': (
                {'version': 'memory-eligibility/1'}
                if self.policy is None
                else self.policy.identity()
            ),
            'decisions': str(self.decisions.path),
            'hold_histories_sha256': [h.sha256 for h in self.hold_sources],
        }


@dataclass
class Roles:
    """Application and evaluator, separate nodes and executors."""

    application: Node
    session: GripperSession
    policy: GraspPolicy
    evaluator_node: Node
    evaluator: RosEvaluator
    joints: object  # retention.JointMonitor
    executors: tuple[SingleThreadedExecutor, SingleThreadedExecutor]
    threads: tuple[threading.Thread, threading.Thread]

    def close(self) -> None:
        """Stop spinning and destroy both nodes."""
        for executor in self.executors:
            executor.shutdown(timeout_sec=1.0)
        for thread in self.threads:
            thread.join(timeout=2.0)
        self.application.destroy_node()  # type: ignore[no-untyped-call]
        self.evaluator_node.destroy_node()  # type: ignore[no-untyped-call]


def start_roles(
    gripper: str,
    object_name: str,
    policy: str,
    config_path: Path,
    memory: Memory | None = None,
    matched_effort: float | None = None,
) -> Roles:
    """Create the application (with ``policy``) and evaluator nodes."""
    catalog = load_capabilities()
    application = rclpy.create_node(
        'adaptive_application', parameter_overrides=[retention.SIM_TIME]
    )
    transport = GatewayTransport(application)
    source = JointStateSource(application)
    session = create_session(catalog, gripper, BACKEND, transport, source)
    bind_session(application, session)
    controller: GraspPolicy
    if policy in (ADAPTIVE, MATCHED, MEMORY_AWARE):
        config = load_adaptive_config(catalog, config_path)
        if policy == MATCHED:
            if matched_effort is None:
                raise SystemExit('the matched comparator needs its chosen effort')
            config = with_initial_effort(config, gripper, matched_effort, BACKEND)
        controller = AdaptiveController(session, config, load_calibrations(), transport)
        if policy == MEMORY_AWARE:
            if memory is None:
                raise SystemExit('the memory-aware policy needs a frozen history (--history)')
            advisor = MemoryAdvisor(
                memory.history,
                memory.selection,
                config,
                gripper,
                BACKEND,
                DEPLOYMENT,
                log=memory.decisions,
                policy=memory.policy,
                hold_sources=memory.hold_sources,
            )
            controller = MemoryAwareController(controller, advisor)
    else:
        profiles = load_profiles(catalog)
        if profiles.status != 'frozen':
            raise SystemExit(f'the profile file is {profiles.status!r}, not frozen')
        controller = ConventionalController(session, profiles)
    evaluator_node = rclpy.create_node('adaptive_evaluator')
    evaluator = RosEvaluator(
        evaluator_node, scenes.pedestal_height(gripper, object_name), spin=False
    )
    joints = retention.JointMonitor(evaluator_node, gripper)
    executors = (SingleThreadedExecutor(), SingleThreadedExecutor())
    executors[0].add_node(application)
    executors[1].add_node(evaluator_node)
    threads = (
        threading.Thread(target=executors[0].spin, daemon=True),
        threading.Thread(target=executors[1].spin, daemon=True),
    )
    for thread in threads:
        thread.start()
    roles = Roles(
        application, session, controller, evaluator_node, evaluator, joints, executors, threads
    )
    why = wait_until_ready(transport, session, retention.STARTUP_TIMEOUT_S)
    if why:
        roles.close()
        raise TimeoutError(f'application not ready: {why}')
    evaluator.wait_ready(retention.STARTUP_TIMEOUT_S)
    return roles


def _grasp_ended(session: GripperSession) -> bool:
    """Return whether the application's grasp command has ended (any result)."""
    retained = session.retained
    if retained is not None and retained.done():
        return True
    return session.engaged and session.active is None


# The bench's task events (05B C07): when the bench itself acted, in
# simulation time, read as the latest simulation stamp at the moment of the
# action. An outcome-confirmation source may use them; they carry no
# simulator state.
REFERENCE_S = 0.3  # the rest window before the grasp, ending when the policy starts


def run_scenario(
    roles: Roles,
    scenario: Scenario,
    criteria: RetentionCriteriaV2,
    bench_events: dict[str, float] | None = None,
    context: TaskContext | None = None,
) -> tuple[PolicyTrial, EvaluationRecordV2, dict[str, object], str]:
    """
    Run one trial: place, policy trial with the load during its window, release.

    With ``bench_events``, the bench's task events are written into it
    (reference_start, reference_end, support_removed, load_start, load_end,
    trial_end); nothing else changes. ``context`` replaces the default task
    context (the scenario's trial id and declared category only), for
    callers that declare more task inputs (05B collection) or run a
    scenario more than once under distinct trial ids.
    """
    evaluator = roles.evaluator
    grasp_point = scenes.GRIPPERS[scenario.gripper].grasp_height
    placed = (scenario.offset_m[0], scenario.offset_m[1], grasp_point)
    evaluator.reset(placed)
    reset = evaluator.latest()
    assert reset is not None
    rest = evaluator.settle(retention.SETTLE_S)
    settle = evaluator.samples_between(reset.stamp + retention.RESET_SKIP_S, rest.stamp)
    if context is None:
        width = scenes.find_object(scenario.object_name).width
        context = TaskContext(
            retention.trial_id(scenario),
            object_category=retention.declared_category(width) or None,
            release_after=False,
        )
    events: dict[str, float] = {
        'reference_start': max(reset.stamp + retention.RESET_SKIP_S, rest.stamp - REFERENCE_S),
        'reference_end': rest.stamp,
    }
    # Application: the policy's trial in a worker thread.
    trials: list[PolicyTrial] = []
    worker = threading.Thread(target=lambda: trials.append(roles.policy.run(context)))
    worker.start()
    # Evaluator: wait for the grasp command to end (or the trial to end without one).
    deadline = time.monotonic() + TRIGGER_TIMEOUT_S
    while worker.is_alive() and not _grasp_ended(roles.session) and time.monotonic() < deadline:
        time.sleep(0.005)
    triggered = evaluator.latest()
    assert triggered is not None
    evaluator.wait_until(triggered.stamp + LOAD_DELAY_S, 30.0)
    held = evaluator.latest()
    assert held is not None
    before = held
    events['support_removed'] = held.stamp
    evaluator.remove_support()
    load, start = evaluator.start_load(
        scenario.load.force_n, criteria.window_s, LOAD_SEGMENT_S, scenario.load.torque_nm
    )
    events['load_start'] = start.stamp
    record: SegmentedLoadRecord = evaluator.wait_load(load, 60.0)
    events['load_end'] = record.end
    events['trial_end'] = record.end + criteria.post_load_s
    window_end = start.stamp + criteria.window_s
    evaluator.wait_until(window_end, 30.0)
    end = evaluator.sample_at(window_end)
    assert end is not None
    after: float | None
    try:
        sample = evaluator.wait_until(record.end + criteria.post_load_s, 30.0)
        after = float(np.linalg.norm(sample.position - start.position))
    except TimeoutError:
        after = None
    worker.join(TRIAL_TIMEOUT_S)
    if not trials:
        raise RuntimeError(f'{context.trial_id}: the policy did not finish')
    trial = trials[0]
    first = settle[0] if settle else rest
    phases: dict[str, float | None] = {
        ev.PLACEMENT_ERROR: float(np.linalg.norm(rest.position - np.array(placed))),
        ev.PLACEMENT_TILT: retention.tilt_deg(rest.orientation),
        ev.REST_MOTION: max(
            (float(np.linalg.norm(s.position - first.position)) for s in settle), default=0.0
        ),
        ev.GRASP_DISPLACEMENT: float(np.linalg.norm(held.position - rest.position)),
        ev.REMOVAL_DISPLACEMENT: float(np.linalg.norm(start.position - before.position)),
        ev.LOAD_DISPLACEMENT: float(np.linalg.norm(end.position - start.position)),
        ev.POST_LOAD_DISPLACEMENT: after,
        ev.LOAD_APPLIED: 1.0 if record.complete else 0.0,
        ev.LOAD_WINDOW: end.stamp - start.stamp,
        ev.GRASP_PEAK_SPEED: ev.peak_speed(
            [
                (s.stamp, tuple(s.position))
                for s in evaluator.samples_between(rest.stamp, held.stamp)
            ]
        ),
        ev.GRASP_JOINT_EXCURSION: roles.joints.largest_between(  # type: ignore[attr-defined]
            rest.stamp, held.stamp
        ),
    }
    result = ev.classify_retention_v2(phases, criteria)
    evaluation = EvaluationRecordV2(
        trial_id=context.trial_id,
        gripper=scenario.gripper,
        backend=BACKEND,
        object_name=scenario.object_name,
        classification=result.classification,
        reason=result.reason,
        criteria=criteria,
        measurements={
            **phases,
            'load_fx_n': scenario.load.force_n[0],
            'load_fy_n': scenario.load.force_n[1],
            'load_fz_n': scenario.load.force_n[2],
        },
        source='evaluator:ros2',
    )
    load_row = {
        'trial_id': context.trial_id,
        'trigger_stamp': triggered.stamp,
        'load_delay_s': LOAD_DELAY_S,
        **record.to_dict(),
    }
    problem = retention.release(roles.session)
    if bench_events is not None:
        bench_events.update(events)
    return trial, evaluation, load_row, problem


def declared_context(inputs: object, scenario: Scenario) -> TaskContext:
    """Return the scenario's task context from the explicit task inputs only."""
    width = scenes.find_object(scenario.object_name).width
    context: TaskContext = inputs.context(  # type: ignore[attr-defined]
        retention.trial_id(scenario),
        scenario.object_name,
        scenario.load.name,
        retention.declared_category(width) or None,
    )
    return context


def run_one(
    roles: Roles,
    policy: str,
    scenario: Scenario,
    scenarios: ScenarioSet,
    recorder: TrialRecorder,
    output: Path,
    log: Callable[[str], object],
    experiences: ExperienceRecorder | None = None,
    inputs: object | None = None,
) -> str:
    """Run and record one scenario; return a problem ('' if none)."""
    criteria = retention.criteria_v2_of(scenarios, scenario)
    assert criteria is not None
    context = None if inputs is None else declared_context(inputs, scenario)
    trial, evaluation, load_row, problem = run_scenario(roles, scenario, criteria, None, context)
    line = recorder.write(trial)
    if experiences is not None:
        # After the trial, from the application's finished record only: the
        # evaluation below is never given to the recorder.
        experiences.record(line)
    with (output / 'evaluation_v2.jsonl').open('a', encoding='utf-8') as stream:
        stream.write(evaluation.to_json() + '\n')
    with (output / 'load.jsonl').open('a', encoding='utf-8') as stream:
        stream.write(json.dumps({**load_row, 'release_problem': problem}) + '\n')
    policy_record = trial.policy_record()
    outcome = trial.record.outcome
    log(
        f'{evaluation.trial_id}: {policy} '
        f'{outcome.label.value if outcome else "no-outcome"} '
        f'{policy_record.get("termination", "")} '
        f'effort {policy_record.get("final_effort", "frozen")}; evaluator '
        f'{evaluation.classification.value}' + (f'; {problem}' if problem else '')
    )
    return f'{evaluation.trial_id}: {problem}' if problem else ''


def run(
    policy: str,
    chosen: Sequence[Scenario],
    output: Path,
    config_path: Path,
    log: Callable[[str], object] = print,
    experience_db: Path | None = None,
    history: Path | None = None,
    memory_config: Path | None = None,
    inputs_path: Path | None = None,
    eligibility_policy: Path | None = None,
    hold_histories: Sequence[Path] = (),
) -> dict[str, object]:
    """
    Run ``chosen`` with ``policy`` (one launch per gripper and object).

    With ``experience_db``, each finished application record is also stored
    as an experience (optional, C37); nothing about it reaches the policy.
    The memory-aware policy reads the frozen ``history`` (never written)
    with ``memory_config`` and needs the task inputs ``inputs_path``;
    ``hold_histories`` are its further frozen holding-effort histories.
    """
    output.mkdir(parents=True, exist_ok=True)
    scenarios = load_scenarios(V2_FILE)
    catalog = load_capabilities()
    files = [Path(V2_FILE)]
    memory: Memory | None = None
    choice: matched.MatchedChoice | None = None
    if policy in READS_HISTORY:
        if history is None:
            raise SystemExit(f'the {policy} policy needs a frozen history (--history)')
        gripper = _history_gripper(history)
        if {r.gripper for r in chosen} != {gripper}:
            raise SystemExit('a history serves only its own gripper: no cross-gripper transfer')
        if experience_db is not None and experience_db.resolve() == history.resolve():
            raise SystemExit('the evaluation never writes to the history')
    elif history is not None:
        raise SystemExit(f'the {policy} policy reads no history')
    # The run's own evaluation database: its experiences and, for the
    # memory-aware policy, its decisions; never read by memory.
    evaluation_store = None if experience_db is None else SqliteExperienceStore(experience_db)
    if policy == MEMORY_AWARE:
        assert history is not None
        if inputs_path is None:
            raise SystemExit('the memory-aware policy needs --task-inputs')
        memory = Memory.open(
            history,
            memory_config,
            output / 'memory_decisions.jsonl',
            evaluation_store,
            eligibility_policy,
            hold_histories,
        )
        if experience_db is not None and any(
            experience_db.resolve() == h.resolve() for h in hold_histories
        ):
            raise SystemExit('the evaluation never writes to a hold history')
        files.append(Path(memory.selection.source))
        if memory.policy is not None:
            files.append(Path(memory.policy.source))
    elif hold_histories:
        raise SystemExit('only the memory-aware policy reads hold histories')
    elif eligibility_policy is not None and policy != MATCHED:
        raise SystemExit('only the memory-aware and matched policies take an eligibility policy')
    if policy == MATCHED:
        assert history is not None
        quality = None
        if eligibility_policy is not None:
            # refuse a malformed policy; count its evidence as the memory arm does
            quality = load_eligibility_policy(eligibility_policy).quality
            files.append(eligibility_policy)
        choice = matched_choice(
            history, config_path, supervised=eligibility_policy is not None, quality=quality
        )
        (output / 'matched_choice.json').write_text(
            json.dumps(choice.to_record(), indent=2) + '\n', encoding='utf-8'
        )
        log(f'matched comparator: {choice.gripper} initial effort {choice.effort:g} {choice.unit}')
    inputs = None if inputs_path is None else task_inputs.load_task_inputs(inputs_path)
    if policy in (ADAPTIVE, MATCHED, MEMORY_AWARE):
        files.append(config_path)
    else:
        files.append(Path(load_profiles(catalog).source))
    if inputs is not None:
        files.append(Path(inputs.source))
    metadata = run_metadata(
        files,
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={
            'harness': 'benchmarks/adaptive_grasping/benchmark.py',
            'benchmark': BENCHMARK,
            'policy': policy,
            'comparator': _comparator(policy),
            'role': 'application',
        },
    )
    recorder = TrialRecorder(output / 'application.jsonl', metadata)
    experiences = None
    if evaluation_store is not None:
        experiences = ExperienceRecorder(
            evaluation_store,
            {'execution': ContextValue(ContextSource.DECLARED, 'simulation')},
            log,
        )
    groups: dict[tuple[str, str], list[Scenario]] = {}
    for scenario in chosen:
        groups.setdefault((scenario.gripper, scenario.object_name), []).append(scenario)
    problems: list[str] = []
    relaunches = 0
    description: dict[str, object] = {}
    rclpy.init()
    try:
        for (gripper, object_name), group in groups.items():
            pending = list(group)
            while pending:
                # A trial whose release fails leaves the simulation in an
                # unknown state: the rest of the group runs in a new launch.
                with retention.simulation(gripper, object_name, output / 'launch.log', 'anchored'):
                    roles = start_roles(
                        gripper,
                        object_name,
                        policy,
                        config_path,
                        memory,
                        None if choice is None else choice.effort,
                    )
                    description = roles.policy.describe().to_record()
                    try:
                        while pending:
                            scenario = pending.pop(0)
                            problem = run_one(
                                roles,
                                policy,
                                scenario,
                                scenarios,
                                recorder,
                                output,
                                log,
                                experiences,
                                inputs,
                            )
                            if problem:
                                problems.append(problem)
                                relaunches += 1 if pending else 0
                                break
                    finally:
                        roles.close()
    finally:
        try_shutdown()
        if experiences is not None:
            experiences.store.close()
        if memory is not None:
            memory.close()
    summary: dict[str, object] = {
        'benchmark': BENCHMARK,
        'policy': policy,
        'comparator': _comparator(policy),
        'description': description,
        'scenario_set': scenarios.version,
        'support': scenarios.support,
        'retention_rule': scenarios.retention_rule,
        'load_delay_s': LOAD_DELAY_S,
        'load_segment_s': LOAD_SEGMENT_S,
        'trials': len(chosen),
        'problems': problems,
        'relaunches': relaunches,
        'memory': None if memory is None else memory.record(),
        'matched': None if choice is None else choice.to_record(),
        'task_inputs': None
        if inputs is None
        else {'version': inputs.version, 'sha256': inputs.sha256},
        'experiences': None
        if experiences is None
        else {
            'database': str(experience_db),
            'statuses': _count(r.status for r in experiences.reports),
        },
    }
    (output / 'run.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    return summary


def _comparator(policy: str) -> str:
    """Return the comparator version a policy runs as ('' for none)."""
    return {CONVENTIONAL: COMPARATOR, MATCHED: matched.COMPARATOR}.get(policy, '')


def matched_choice(
    history: Path,
    config_path: Path,
    supervised: bool = False,
    quality: EvidenceQualityIndex | None = None,
) -> matched.MatchedChoice:
    """
    Choose the matched comparator's effort once, from the frozen history.

    ``supervised``: count successes as the memory-aware arm does under
    memory-eligibility/2+sim-supervised (05F C15); ``quality``: and only
    qualified trials, as under memory-eligibility/3+evidence-quality (06B).
    """
    gripper = _history_gripper(history)
    collection = load_collection_config()
    grid = collection.grippers[gripper]
    frozen = load_adaptive_config(load_capabilities(), config_path).parameters(gripper, BACKEND)
    if abs(frozen.contact_effort.value - grid.baseline) > 1e-9:
        raise SystemExit('the adaptive baseline is not the collection grid baseline')
    with open_frozen(history) as view:
        return matched.choose_from_history(
            view,
            gripper,
            grid.initial_efforts,
            grid.baseline,
            grid.unit,
            view.sha256,
            supervised=supervised,
            quality=quality,
        )


def _history_gripper(history: Path) -> str:
    """Return the one gripper a frozen history holds (from its manifest)."""
    from grasping_control.memory.freeze import load_manifest

    summary = load_manifest(history).get('summary')
    cells = summary.get('cells') if isinstance(summary, dict) else None
    grippers = sorted(cells) if isinstance(cells, dict) else []
    if len(grippers) != 1:
        raise SystemExit(f'{history}: a history must hold exactly one gripper, not {grippers}')
    return str(grippers[0])


def _count(values: Iterable[str]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for value in values:
        counts[value] = counts.get(value, 0) + 1
    return counts


def main(argv: Sequence[str] | None = None) -> int:
    """Parse the arguments and run."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--policy', choices=POLICIES, required=True)
    parser.add_argument('--split', action='append', choices=SPLITS, required=True)
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--object', action='append', default=[])
    parser.add_argument('--load', action='append', default=[])
    parser.add_argument('--repetitions', type=int, default=None)
    parser.add_argument('--config', type=Path, default=DEFAULT_ADAPTIVE_CONFIG)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--experience-db',
        type=Path,
        default=None,
        help='also store each finished trial as an experience (off by default)',
    )
    parser.add_argument('--history', type=Path, default=None, help='frozen history (memory_aware)')
    parser.add_argument('--memory-config', type=Path, default=None)
    parser.add_argument('--eligibility-policy', type=Path, default=None)
    parser.add_argument('--task-inputs', type=Path, default=None)
    parser.add_argument('--hold-history', type=Path, action='append', default=[])
    arguments = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    scenarios = load_scenarios(V2_FILE)
    chosen = retention.select(
        scenarios,
        arguments.split,
        arguments.gripper,
        arguments.object,
        arguments.load,
        arguments.repetitions,
    )
    summary = run(
        arguments.policy,
        chosen,
        arguments.output,
        arguments.config,
        experience_db=arguments.experience_db,
        history=arguments.history,
        memory_config=arguments.memory_config,
        eligibility_policy=arguments.eligibility_policy,
        inputs_path=arguments.task_inputs,
        hold_histories=arguments.hold_history,
    )
    print(json.dumps({k: v for k, v in summary.items() if k != 'description'}))
    return 0  # release problems are recorded in run.json and load.jsonl


if __name__ == '__main__':
    sys.exit(main())

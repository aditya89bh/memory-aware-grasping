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
The grasping application as a ROS 2 node.

``conventional_grasp`` runs a fixed number of grasp trials on one
simulated gripper through the gripper command gateway, records each
trial (JSON Lines, ``application.recording``) and exits. It is the
application side only: it reads ``/joint_states`` and the gateway's action,
readiness service and outcome topic (names configurable), never simulator
ground truth, and no evaluator data enters its records. No custom
messages.

Parameters (ROS 2):

- ``policy``: ``conventional`` (the default: the frozen profiles, as
  before), ``adaptive`` (the frozen adaptive controller) or
  ``memory_aware`` (05A C21: the adaptive controller with optional
  pre-grasp memory advice). Each is selected on its own;
- ``adaptive_config_file`` (empty: the installed frozen adaptive
  configuration) for the adaptive and memory-aware policies;
- ``memory_db``: the SQLite experience store the memory-aware policy
  reads its history from and records its decisions in; empty (the
  default): memory disabled, and the memory-aware policy runs exactly the
  frozen adaptive controller. ``memory_config_file`` (empty: the installed
  ``memory_selection.yaml``). Both are refused for the other policies;
- ``task_file``: a YAML file with the task's declarations (``object`` and
  ``environment`` attributes with units, as ``TaskContext`` accepts);
  declared, never read from the simulation. Empty: nothing declared;
- ``gripper`` (required) and ``backend`` (``trajectory``: the force_pid
  simulation; the baseline has profiles for no other backend);
- ``object_category``: the category the task declares (empty: undeclared,
  the profile file's fallback);
- ``trials``, ``trial_prefix``, ``release_after``: more than one trial
  needs ``release_after``, since after a grasp only a release is accepted;
- ``experience_db``: an SQLite experience store (grasping_control.memory);
  empty (the default): no experience is recorded. Recording happens after
  each trial from its finished record and never affects the trials;
- ``record_file`` (empty: no record), ``profiles_file`` (empty: the
  installed one), ``seed`` (recorded only; the baseline is deterministic),
  ``repository`` (a checkout whose git commit is recorded);
- ``startup_timeout_s``: how long to wait for the gateway and current
  observations;
- ``command_action``, ``ready_service``, ``outcomes_topic``,
  ``joint_states_topic``: the gateway's and the joint states' names.

The memory store is opened only for the memory-aware policy with a
``memory_db``; nothing else reads it. When ``experience_db`` names the same
file, one store records the experiences and links each decision to the
trial that executed it.

Exit status: 0 when every trial ran (whatever its outcome: a completed
command is not a successful grasp, and the outcome is the application's
own classification, not an evaluator label); 1 for a configuration error;
2 when the gateway or the observations did not become ready; 3 when trials
stopped early because the session requires recovery (the baseline never
recovers or releases on its own).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
import sys
import threading
import time
from typing import Protocol

from grasping_control.adapters.gateway_client import COMMAND_ACTION
from grasping_control.application.adaptive import AdaptiveController
from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.conventional import ConventionalController
from grasping_control.application.effort import EffortTransport
from grasping_control.application.grippers import create_session
from grasping_control.application.memory_aware import MemoryAwareController
from grasping_control.application.policy import (
    ADAPTIVE,
    CONVENTIONAL,
    IMPLEMENTED,
    MEMORY_AWARE,
    PolicyDescription,
    PolicyTrial,
)
from grasping_control.application.profiles import load_profiles
from grasping_control.application.recording import run_metadata, trial_record, TrialRecorder
from grasping_control.application.ros import (
    bind_session,
    GatewayTransport,
    JOINT_STATES_TOPIC,
    JointStateSource,
    OUTCOMES_TOPIC,
    READY_SERVICE,
)
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GripperSession
from grasping_control.application.state import SessionState
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.context import ContextSource, ContextValue
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.selection_config import load_selection_config
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.sensing.calibration import load_calibrations
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import try_shutdown
import yaml

EXIT_OK = 0
EXIT_CONFIGURATION = 1
EXIT_NOT_READY = 2
EXIT_RECOVERY_REQUIRED = 3
BACKENDS = ('trajectory',)
# What the deployment declares about every trial's environment.
DEPLOYMENT = {'execution': ContextValue(ContextSource.DECLARED, 'simulation')}


class Readiness(Protocol):
    """Says why the gateway cannot take a goal now ('' if it can)."""

    def readiness(self) -> str:
        """Return why not ('' when ready)."""
        ...


class ConfigurationError(ValueError):
    """The node's parameters cannot run a trial."""


class Policy(Protocol):
    """A grasp policy bound to the session it runs on."""

    @property
    def session(self) -> GripperSession:
        """Return the gripper session."""
        ...

    def describe(self) -> PolicyDescription:
        """Return the policy's kind and configuration provenance."""
        ...

    def run(self, context: TaskContext) -> PolicyTrial:
        """Run one trial for ``context``."""
        ...


@dataclass(frozen=True)
class NodeSettings:
    """The node's parameters, checked."""

    gripper: str
    backend: str = 'trajectory'
    policy: str = CONVENTIONAL
    adaptive_config_file: str = ''  # empty: the installed frozen adaptive configuration
    memory_db: str = ''  # memory-aware only; empty: memory disabled
    memory_config_file: str = ''  # memory-aware only; empty: the installed selection config
    task_file: str = ''  # the task's declarations (YAML); empty: none
    object_category: str = ''
    trials: int = 1
    trial_prefix: str = 'trial'
    release_after: bool = False
    record_file: str = ''
    experience_db: str = ''  # SQLite experience store; empty: experiences not recorded
    profiles_file: str = ''
    seed: int = 0
    repository: str = ''  # a git checkout whose commit is recorded (empty: 'unknown')
    startup_timeout_s: float = 30.0
    command_action: str = COMMAND_ACTION
    ready_service: str = READY_SERVICE
    outcomes_topic: str = OUTCOMES_TOPIC
    joint_states_topic: str = JOINT_STATES_TOPIC

    def __post_init__(self) -> None:
        """Refuse parameters that cannot run (before anything moves)."""
        if not self.gripper:
            raise ConfigurationError('the gripper parameter is required')
        if self.backend not in BACKENDS:
            raise ConfigurationError(
                f'backend {self.backend!r} has no conventional profiles; use one of {BACKENDS}'
            )
        if self.policy not in IMPLEMENTED:
            raise ConfigurationError(f'policy {self.policy!r} is not one of {IMPLEMENTED}')
        if self.policy != MEMORY_AWARE and (self.memory_db or self.memory_config_file):
            raise ConfigurationError(
                'memory_db and memory_config_file need the memory_aware policy'
            )
        if self.policy == CONVENTIONAL and self.adaptive_config_file:
            raise ConfigurationError(
                'adaptive_config_file needs the adaptive or memory_aware policy'
            )
        if self.policy != CONVENTIONAL and self.profiles_file:
            raise ConfigurationError('profiles_file is for the conventional policy')
        if self.trials < 1:
            raise ConfigurationError('trials must be at least 1')
        if self.trials > 1 and not self.release_after:
            raise ConfigurationError(
                'more than one trial needs release_after: after a grasp only a release is '
                'accepted, and the baseline never releases on its own'
            )
        if not self.trial_prefix:
            raise ConfigurationError('trial_prefix must not be empty')
        if not self.startup_timeout_s > 0.0:
            raise ConfigurationError('startup_timeout_s must be positive')
        for name in ('command_action', 'ready_service', 'outcomes_topic', 'joint_states_topic'):
            if not getattr(self, name):
                raise ConfigurationError(f'{name} must not be empty')

    def contexts(self) -> list[TaskContext]:
        """Return the declared task context of each trial (with the task file's declarations)."""
        declared = self.declarations()
        return [
            TaskContext.from_mapping(
                {
                    'trial_id': f'{self.trial_prefix}-{index + 1}',
                    'object_category': self.object_category or None,
                    'release_after': self.release_after,
                    **declared,
                }
            )
            for index in range(self.trials)
        ]

    def declarations(self) -> dict[str, object]:
        """Return the object and environment the task file declares; none without a file."""
        if not self.task_file:
            return {}
        try:
            data = yaml.safe_load(Path(self.task_file).read_text(encoding='utf-8'))
        except (OSError, yaml.YAMLError) as error:
            raise ConfigurationError(f'task_file: {error}') from error
        if not isinstance(data, Mapping) or set(data) - {'object', 'environment'}:
            raise ConfigurationError('task_file declares only object and environment')
        return {str(k): v for k, v in data.items()}


@dataclass
class BuiltPolicy:
    """The policy a node runs, the files it was configured from and what to close."""

    controller: Policy
    sources: list[Path]
    memory: SqliteExperienceStore | None = None  # the memory-aware history and audit trail


def build_policy(
    settings: NodeSettings,
    session: GripperSession,
    transport: EffortTransport,
    catalog: CapabilityCatalog,
    log: Callable[[str], object] = print,
    clock: Callable[[], float] = time.time,
) -> BuiltPolicy:
    """
    Return the policy ``settings`` select, on ``session``; raise ConfigurationError.

    ``clock`` is the wall clock memory decisions are made at.
    """
    try:
        if settings.policy == CONVENTIONAL:
            path = Path(settings.profiles_file) if settings.profiles_file else None
            profiles = load_profiles(catalog, path)
            return BuiltPolicy(ConventionalController(session, profiles), [Path(profiles.source)])
        path = Path(settings.adaptive_config_file) if settings.adaptive_config_file else None
        config = load_adaptive_config(catalog, path)
        adaptive = AdaptiveController(session, config, load_calibrations(), transport)
        sources = [Path(config.source)]
        if settings.policy == ADAPTIVE:
            return BuiltPolicy(adaptive, sources)
        if not settings.memory_db:
            log('memory-aware policy without memory_db: memory disabled (frozen adaptive)')
            return BuiltPolicy(MemoryAwareController(adaptive), sources)
        path = Path(settings.memory_config_file) if settings.memory_config_file else None
        selection = load_selection_config(path)
        store = SqliteExperienceStore(settings.memory_db)
    except (ValueError, KeyError, OSError) as error:
        raise ConfigurationError(str(error)) from error
    advisor = MemoryAdvisor(
        store,
        selection,
        config,
        settings.gripper,
        settings.backend,
        DEPLOYMENT,
        clock=clock,
        log=store,
    )
    sources.append(Path(selection.source))
    return BuiltPolicy(MemoryAwareController(adaptive, advisor), sources, store)


@dataclass
class RunSummary:
    """What a run did (application view; no evaluator labels)."""

    trials: list[PolicyTrial] = field(default_factory=list)
    stopped: str = ''  # why trials stopped early ('' if all ran)

    @property
    def exit_status(self) -> int:
        """Return the node's exit status for this run."""
        return EXIT_RECOVERY_REQUIRED if self.stopped else EXIT_OK


def run_trials(
    controller: Policy,
    contexts: Sequence[TaskContext],
    record: Callable[[PolicyTrial], object] | None = None,
    log: Callable[[str], None] = print,
) -> RunSummary:
    """Run ``contexts`` in order; stop when the session can take no further trial."""
    summary = RunSummary()
    session = controller.session
    for index, context in enumerate(contexts):
        trial = controller.run(context)
        summary.trials.append(trial)
        if record is not None:
            record(trial)
        log(_describe(trial))
        remaining = len(contexts) - index - 1
        state = session.state.state
        if remaining and state is SessionState.RECOVERY_REQUIRED:
            summary.stopped = (
                f'session requires recovery ({session.state.recovery_reason}); '
                f'{remaining} trial(s) not run'
            )
        elif remaining and session.engaged:
            summary.stopped = f'the grip is kept (no release); {remaining} trial(s) not run'
        if summary.stopped:
            log(summary.stopped)
            break
    return summary


def _describe(trial: PolicyTrial) -> str:
    record = trial.record
    outcome = record.outcome
    label = 'none' if outcome is None else outcome.label.value
    reason = '' if outcome is None else outcome.reason
    statuses = ', '.join(r.status.value for r in record.results)
    return (
        f'{record.trial_id}: profile {record.profile_id}, commands [{statuses}], '
        f'application outcome {label} ({reason}); errors: {len(record.errors)}'
    )


def _run_extra(node: str, settings: NodeSettings, built: BuiltPolicy) -> dict[str, str]:
    if settings.policy == CONVENTIONAL:  # as recorded before 05A
        return {'node': node, 'profiles_file': str(built.sources[0])}
    return {
        'node': node,
        'policy': settings.policy,
        'config_files': ', '.join(str(p) for p in built.sources),
        'memory_db': settings.memory_db,
    }


def wait_until_ready(
    transport: Readiness,
    session: GripperSession,
    timeout_s: float,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> str:
    """Wait for the gateway and a current aperture; return why not ('' when ready)."""
    deadline = clock() + timeout_s
    while True:
        why = transport.readiness() or _observation_problem(session)
        if not why or clock() >= deadline:
            return why
        sleep(0.1)


def _observation_problem(session: GripperSession) -> str:
    aperture = session.get_observations().observation['aperture']
    if aperture.current:
        return ''
    return f'aperture observation is {aperture.status.value}: {aperture.reason}'


def main(argv: list[str] | None = None) -> None:
    """Run the node (``ros2 run grasping_control conventional_grasp``)."""
    rclpy.init(args=argv)
    node = Node('conventional_grasp')
    status = EXIT_CONFIGURATION
    executor = SingleThreadedExecutor()
    spinner = threading.Thread(target=executor.spin, daemon=True)
    try:
        try:
            settings = _settings(node)
        except ConfigurationError as error:
            node.get_logger().error(f'configuration: {error}')  # type: ignore[no-untyped-call]
            return
        status = _run(node, executor, spinner, settings)
    finally:
        executor.shutdown(timeout_sec=1.0)
        if spinner.is_alive():
            spinner.join(timeout=2.0)  # never exit with the executor still spinning
        node.destroy_node()  # type: ignore[no-untyped-call]
        try_shutdown()
        sys.exit(status)


def _settings(node: Node) -> NodeSettings:
    defaults = NodeSettings.__dataclass_fields__
    values: dict[str, object] = {}
    for name, definition in defaults.items():
        default = definition.default if name != 'gripper' else ''
        value = node.declare_parameter(name, default).value
        values[name] = value
    return NodeSettings(**values)  # type: ignore[arg-type]


def _run(
    node: Node, executor: SingleThreadedExecutor, spinner: threading.Thread, settings: NodeSettings
) -> int:
    logger = node.get_logger()  # type: ignore[no-untyped-call]
    catalog = load_capabilities()
    try:
        contexts = settings.contexts()
    except (ConfigurationError, ValueError) as error:
        logger.error(f'configuration: {error}')
        return EXIT_CONFIGURATION
    transport = GatewayTransport(
        node,
        command_action=settings.command_action,
        ready_service=settings.ready_service,
        outcomes_topic=settings.outcomes_topic,
    )
    source = JointStateSource(node, settings.joint_states_topic)
    try:
        session = create_session(catalog, settings.gripper, settings.backend, transport, source)
    except KeyError as error:
        logger.error(f'configuration: {error}')
        return EXIT_CONFIGURATION
    try:
        built = build_policy(settings, session, transport, catalog, logger.info)
    except ConfigurationError as error:
        logger.error(f'configuration: {error}')
        return EXIT_CONFIGURATION
    try:
        return _run_policy(node, executor, spinner, settings, transport, session, built, contexts)
    finally:
        if built.memory is not None:
            built.memory.close()


def _run_policy(
    node: Node,
    executor: SingleThreadedExecutor,
    spinner: threading.Thread,
    settings: NodeSettings,
    transport: GatewayTransport,
    session: GripperSession,
    built: BuiltPolicy,
    contexts: Sequence[TaskContext],
) -> int:
    logger = node.get_logger()  # type: ignore[no-untyped-call]
    bind_session(node, session)
    executor.add_node(node)
    spinner.start()
    why = wait_until_ready(transport, session, settings.startup_timeout_s)
    if why:
        logger.error(f'not ready after {settings.startup_timeout_s} s: {why}')
        return EXIT_NOT_READY
    metadata = run_metadata(
        built.sources,
        seed=settings.seed,
        repository=Path(settings.repository) if settings.repository else None,
        extra=_run_extra(node.get_fully_qualified_name(), settings, built),
    )
    recorder = (
        TrialRecorder(Path(settings.record_file), metadata) if settings.record_file else None
    )
    experiences = None
    shared = (
        built.memory is not None
        and Path(settings.experience_db).resolve() == Path(settings.memory_db).resolve()
    )
    if settings.experience_db:
        # Optional (C37): after each trial, from its finished record only.
        experiences = ExperienceRecorder(
            built.memory
            if shared and built.memory is not None
            else SqliteExperienceStore(settings.experience_db),
            DEPLOYMENT,
            logger.warning,
        )

    def record(trial: PolicyTrial) -> None:
        line = recorder.write(trial) if recorder is not None else trial_record(trial, metadata)
        if experiences is not None:
            experiences.record(line)

    try:
        summary = run_trials(
            built.controller,
            contexts,
            record if recorder is not None or experiences is not None else None,
            logger.info,
        )
    finally:
        if experiences is not None and not shared:
            experiences.store.close()
    logger.info(
        f'{len(summary.trials)} of {settings.trials} trial(s) run'
        + (f'; records in {settings.record_file}' if recorder else '')
    )
    return summary.exit_status

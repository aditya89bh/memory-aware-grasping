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
The conventional grasping application as a ROS 2 node.

``conventional_grasp`` runs a fixed number of conventional grasp trials on
one simulated gripper through the gripper command gateway, records each
trial (JSON Lines, ``application.recording``) and exits. It is the
application side only: it reads ``/joint_states`` and the gateway's action,
readiness service and outcome topic (names configurable), never simulator
ground truth, and no evaluator data enters its records. No custom
messages.

Parameters (ROS 2):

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

Exit status: 0 when every trial ran (whatever its outcome: a completed
command is not a successful grasp, and the outcome is the application's
own classification, not an evaluator label); 1 for a configuration error;
2 when the gateway or the observations did not become ready; 3 when trials
stopped early because the session requires recovery (the baseline never
recovers or releases on its own).
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
import sys
import threading
import time
from typing import Protocol

from grasping_control.adapters.gateway_client import COMMAND_ACTION
from grasping_control.application.conventional import ConventionalController, ConventionalTrial
from grasping_control.application.grippers import create_session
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
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.context import ContextSource, ContextValue
from grasping_control.memory.recording import ExperienceRecorder
from grasping_control.memory.sqlite_store import SqliteExperienceStore
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import try_shutdown

EXIT_OK = 0
EXIT_CONFIGURATION = 1
EXIT_NOT_READY = 2
EXIT_RECOVERY_REQUIRED = 3
BACKENDS = ('trajectory',)


class Readiness(Protocol):
    """Says why the gateway cannot take a goal now ('' if it can)."""

    def readiness(self) -> str:
        """Return why not ('' when ready)."""
        ...


class ConfigurationError(ValueError):
    """The node's parameters cannot run a trial."""


@dataclass(frozen=True)
class NodeSettings:
    """The node's parameters, checked."""

    gripper: str
    backend: str = 'trajectory'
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
        """Return the declared task context of each trial."""
        return [
            TaskContext(
                f'{self.trial_prefix}-{index + 1}',
                object_category=self.object_category or None,
                release_after=self.release_after,
            )
            for index in range(self.trials)
        ]


@dataclass
class RunSummary:
    """What a run did (application view; no evaluator labels)."""

    trials: list[ConventionalTrial] = field(default_factory=list)
    stopped: str = ''  # why trials stopped early ('' if all ran)

    @property
    def exit_status(self) -> int:
        """Return the node's exit status for this run."""
        return EXIT_RECOVERY_REQUIRED if self.stopped else EXIT_OK


def run_trials(
    controller: ConventionalController,
    contexts: Sequence[TaskContext],
    record: Callable[[ConventionalTrial], object] | None = None,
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


def _describe(trial: ConventionalTrial) -> str:
    record = trial.record
    outcome = record.outcome
    label = 'none' if outcome is None else outcome.label.value
    reason = '' if outcome is None else outcome.reason
    statuses = ', '.join(r.status.value for r in record.results)
    return (
        f'{record.trial_id}: profile {record.profile_id}, commands [{statuses}], '
        f'application outcome {label} ({reason}); errors: {len(record.errors)}'
    )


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
    profiles_path = Path(settings.profiles_file) if settings.profiles_file else None
    try:
        profiles = load_profiles(catalog, profiles_path)
    except ValueError as error:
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
    bind_session(node, session)
    executor.add_node(node)
    spinner.start()
    why = wait_until_ready(transport, session, settings.startup_timeout_s)
    if why:
        logger.error(f'not ready after {settings.startup_timeout_s} s: {why}')
        return EXIT_NOT_READY
    metadata = run_metadata(
        [Path(profiles.source)],
        seed=settings.seed,
        repository=Path(settings.repository) if settings.repository else None,
        extra={'node': node.get_fully_qualified_name(), 'profiles_file': profiles.source},
    )
    recorder = (
        TrialRecorder(Path(settings.record_file), metadata) if settings.record_file else None
    )
    experiences = None
    if settings.experience_db:
        # Optional (C37): after each trial, from its finished record only.
        experiences = ExperienceRecorder(
            SqliteExperienceStore(settings.experience_db),
            {'execution': ContextValue(ContextSource.DECLARED, 'simulation')},
            logger.warning,
        )

    def record(trial: ConventionalTrial) -> None:
        line = recorder.write(trial) if recorder is not None else trial_record(trial, metadata)
        if experiences is not None:
            experiences.record(line)

    controller = ConventionalController(session, profiles)
    try:
        summary = run_trials(
            controller,
            settings.contexts(),
            record if recorder is not None or experiences is not None else None,
            logger.info,
        )
    finally:
        if experiences is not None:
            experiences.store.close()
    logger.info(
        f'{len(summary.trials)} of {settings.trials} trial(s) run'
        + (f'; records in {settings.record_file}' if recorder else '')
    )
    return summary.exit_status

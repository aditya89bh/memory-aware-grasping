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
The conventional baseline grasp controller: fixed profiles, no adaptation.

One trial, in order (docs/architecture/0004, section D):

1. read the session's capabilities and require open, grasp and release;
2. select the profile from the declared task context (``selection``);
3. validate every command of the trial before any motion (the session's
   resolver);
4. open to the profile's aperture;
5. close: a grasp toward the closing target at the profile's speed and
   effort; it ends when the fingers reach the target or stop (contact);
6. observe for the profile's bounded window; the last grasp target stays
   commanded meanwhile, which is *not* a verified hold (with force_pid the
   effort can keep building after a stall);
7. classify the outcome from the evidence the application has (gateway
   result, aperture series, task declaration): mostly UNKNOWN, since no
   backend observes retention; completion is not success;
8. record the trial (diagnostic only);
9. release only if the task asks for it.

Parameters never change during or between trials, and nothing is
retrieved from earlier trials. The controller runs outside ROS executor
callbacks (the main thread or a worker); every wait is bounded by the
session's own budgets, and the session's deadline timer keeps running.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
import time

from grasping_control.application.classifier import ClassifierSettings, classify_grasp
from grasping_control.application.evidence import (
    aperture_evidence,
    command_evidence,
    RULE_VERSION,
    task_evidence,
)
from grasping_control.application.profiles import GraspProfile, ProfileSet
from grasping_control.application.protocol import CommandHandle, OperationRefusedError
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspOutcome,
    GraspRecord,
    ObservationSnapshot,
    Operation,
    OutcomeLabel,
    Stamp,
)
from grasping_control.application.selection import (
    ProfileSelectionError,
    select_profile,
    Selection,
    TaskContext,
)
from grasping_control.application.session import GripperSession

REQUIRED = (Operation.OPEN, Operation.GRASP, Operation.RELEASE)
HOLD_NOTE = 'the last grasp target stays commanded while observed; not a verified hold'


@dataclass(frozen=True)
class ControllerSettings:
    """How the controller waits and samples (not grasp parameters)."""

    period_s: float = 0.05  # wait and observation sampling period
    wait_slack_s: float = 1.0  # beyond the session's own bounds


@dataclass(frozen=True)
class ConventionalTrial:
    """A finished trial: its record and how its profile was selected."""

    record: GraspRecord
    selection: Selection | None
    snapshots: tuple[ObservationSnapshot, ...] = ()


@dataclass
class _Trial:
    context: TaskContext
    started: Stamp = field(default_factory=Stamp.now)
    command_ids: list[str] = field(default_factory=list)
    results: list[CommandResult] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    snapshots: list[ObservationSnapshot] = field(default_factory=list)
    selection: Selection | None = None


class ConventionalController:
    """Runs conventional grasp trials on one session with fixed profiles."""

    def __init__(
        self,
        session: GripperSession,
        profiles: ProfileSet,
        classifier: ClassifierSettings | None = None,
        settings: ControllerSettings | None = None,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        """Bind the session and the profile set (both fixed for every trial)."""
        self.session = session
        self.profiles = profiles
        self.classifier = classifier or ClassifierSettings()
        self.settings = settings or ControllerSettings()
        self._sleep = sleep
        self._clock = clock

    # -- the trial --------------------------------------------------------------

    def run(self, context: TaskContext) -> ConventionalTrial:
        """Run one trial for ``context``; never raises for a refused or failed step."""
        trial = _Trial(context)
        outcome = self._attempt(trial)
        return self._finish(trial, outcome)

    def _attempt(self, trial: _Trial) -> GraspOutcome:
        capabilities = self.session.get_capabilities()
        missing = [op.value for op in REQUIRED if not capabilities.supports(op)]
        if missing:
            return self._not_run(trial, f'the gripper does not support {missing}')
        try:
            trial.selection = select_profile(
                self.profiles, capabilities.gripper_id, capabilities.backend_id, trial.context
            )
        except ProfileSelectionError as error:
            return self._not_run(trial, f'no profile: {error}')
        profile = trial.selection.profile
        refused = self._validate(profile, trial)
        if refused:
            return self._not_run(trial, f'invalid profile command: {refused}')
        opened = self._execute(profile, Operation.OPEN, trial)
        if opened is None or opened.status is not ExecutionStatus.SUCCEEDED:
            return self._stopped(trial, 'open', opened)
        grasped = self._execute(profile, Operation.GRASP, trial)
        if grasped is None or not _grasp_completed(grasped):
            return self._stopped(trial, 'grasp', grasped)
        self._observe(profile, trial)
        outcome = classify_grasp(
            trial.context.trial_id,
            [
                command_evidence(grasped),
                aperture_evidence(trial.snapshots),
                task_evidence(_strings(trial.context.to_record())),
            ],
            self.classifier,
        )
        if trial.context.release_after:
            released = self._execute(profile, Operation.RELEASE, trial)
            if released is None or released.status is not ExecutionStatus.SUCCEEDED:
                status = 'no result' if released is None else released.status.value
                trial.errors.append(f'release: {status}')
        return outcome

    def _validate(self, profile: GraspProfile, trial: _Trial) -> str:
        """Resolve every command of the trial before any motion ('' if all valid)."""
        for operation in REQUIRED:
            command = profile.command(operation, self._command_id(trial, operation))
            try:
                self.session.resolver.resolve(command)
            except OperationRefusedError as refused:
                return f'{operation.value}: {refused}'
        return ''

    def _execute(
        self, profile: GraspProfile, operation: Operation, trial: _Trial
    ) -> CommandResult | None:
        """Submit one profile command and wait (bounded) for its result."""
        command_id = self._command_id(trial, operation)
        trial.command_ids.append(command_id)
        try:
            handle = self.session.submit(profile.command(operation, command_id))
        except OperationRefusedError as refused:
            if refused.result is not None:
                trial.results.append(refused.result)
            trial.errors.append(f'{operation.value} refused: {refused}')
            return refused.result
        result = self._wait(handle, profile.command_deadline_s)
        if result is None:
            trial.errors.append(f'{operation.value}: no result within the wait bound')
            return None
        trial.results.append(result)
        return result

    def _wait(self, handle: CommandHandle, timeout_s: float) -> CommandResult | None:
        budget = self.session.budget
        bound = (
            budget.acceptance_s
            + max(timeout_s, budget.gateway_execution_s)
            + budget.response_margin_s
            + budget.settle_s
            + self.settings.wait_slack_s
        )
        deadline = self._clock() + bound
        while not handle.done():
            if self._clock() > deadline:
                return None
            self._sleep(self.settings.period_s)
        return handle.result()

    def _observe(self, profile: GraspProfile, trial: _Trial) -> None:
        """Sample the observations over the profile's bounded window."""
        end = self._clock() + profile.observation_window_s
        trial.snapshots.append(self.session.get_observations())
        while self._clock() < end:
            self._sleep(self.settings.period_s)
            trial.snapshots.append(self.session.get_observations())

    # -- endings ----------------------------------------------------------------

    def _not_run(self, trial: _Trial, reason: str) -> GraspOutcome:
        trial.errors.append(reason)
        return _unknown(trial, f'not run: {reason}')

    def _stopped(self, trial: _Trial, step: str, result: CommandResult | None) -> GraspOutcome:
        status = 'no result' if result is None else result.status.value
        reason = f'{step} did not complete ({status})'
        if result is not None and result.reason:
            reason += f': {result.reason}'
        return _unknown(trial, f'stopped: {reason}')

    def _finish(self, trial: _Trial, outcome: GraspOutcome) -> ConventionalTrial:
        selection = trial.selection
        profile = selection.profile if selection else None
        capabilities = self.session.get_capabilities()
        provenance = {
            'profiles_schema': self.profiles.schema,
            'profiles_version': self.profiles.version,
            'profiles_status': self.profiles.status,
            'profiles_sha256': self.profiles.sha256,
            'classifier_rule_version': outcome.rule_version,
            'hold': HOLD_NOTE,
        }
        if selection is not None:
            provenance.update(_strings(selection.to_record()))
        record = GraspRecord(
            trial.context.trial_id,
            capabilities.gripper_id,
            capabilities.backend_id,
            profile.profile_id if profile else None,
            profile.version if profile else None,
            _strings(trial.context.to_record()),
            tuple(trial.command_ids),
            tuple(trial.results),
            outcome,
            trial.started,
            Stamp.now(),
            retries=0,
            errors=tuple(trial.errors),
            provenance=provenance,
        )
        return ConventionalTrial(record, selection, tuple(trial.snapshots))

    @staticmethod
    def _command_id(trial: _Trial, operation: Operation) -> str:
        return f'{trial.context.trial_id}-{operation.value}'


def _grasp_completed(result: CommandResult) -> bool:
    """Return whether a grasp completed: reached its target, or stopped on its own (a stall)."""
    if result.status is ExecutionStatus.SUCCEEDED:
        return True
    return result.status is ExecutionStatus.ABORTED and result.stalled is True


def _unknown(trial: _Trial, reason: str) -> GraspOutcome:
    return GraspOutcome(trial.context.trial_id, OutcomeLabel.UNKNOWN, reason, RULE_VERSION)


def _strings(data: dict[str, object]) -> dict[str, str]:
    return {key: '' if value is None else str(value) for key, value in data.items()}

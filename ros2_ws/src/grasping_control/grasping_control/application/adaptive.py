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
The adaptive grasp controller: bounded, rule-based, current observations only.

One trial (states of grasping_control.application.adaptive_state):

1. INITIALISING: require open, grasp, release and an effort input; take the
   gripper's parameters from the adaptive configuration and resolve every
   command before any motion.
2. OPENING: open to the declared category's aperture.
3. APPROACHING: close toward the closing target. With an approach margin
   and a declared category, first close at the approach speed only to the
   category's largest declared width plus the margin; once that command
   reached its target in free motion, close the rest at the contact speed
   (the only speed change, always in free motion). The approach is a MOVE
   (no object expected): a potential contact during it ends the trial
   (contact_during_approach: the object is wider than declared), and one
   during the grasp ends the closing there: no new trajectory is started
   under load.
4. POTENTIAL_CONTACT: the production contact detector (stall over 50 ms or
   a velocity drop; sensing.contact), or the gateway's own stall report,
   says the fingers stopped short of the target and of the closed stop.
   The controller waits for the command to end and the fingers to settle.
   Closing to the target or to the closed stop is an empty closure: the
   trial ends (no_contact), nothing is re-grasped.
5. OBSERVING: the last target stays commanded (not a verified hold); the
   potential-loss monitor (sensing.retention) watches the fingers from
   where they settled. The effort rule (C16, ``_effort_rule``) moves the
   limit toward the configured hold effort in bounded steps (ADJUSTING
   while the gateway answers); with hold effort = contact effort no rule
   applies and the parameters are retained.
6. The outcome is classified exactly as the conventional controller's
   (command, aperture and task evidence; mostly UNKNOWN).

Every decision uses only the trial's own current observations (joint
positions through the production sensing interface) and the gateway's
answers; never simulator ground truth, evaluator data or earlier trials.

Termination and fallback (C17): the trial ends, the grip is kept and
nothing is released or re-grasped, on a failed or unresolved command, an
empty closure, a potential loss, an unanswered adjustment (the effort
limit is then unknown), more than ``max_invalid_observations``
consecutive invalid, stale or missing samples (missing: no new joint state
although simulation time has moved on by a period), or ``max_duration_s``. An
exhausted adjustment budget or a refused adjustment only stops further
adjustment.
"""

from __future__ import annotations

from collections.abc import Callable
import contextlib
from dataclasses import dataclass, field
import time

from grasping_control.adjustment import Code
from grasping_control.application.adaptive_config import (
    AdaptiveConfig,
    AdaptiveParameters,
    INTERVAL_APPLIED,
)
from grasping_control.application.adaptive_state import (
    AdaptiveState,
    AdaptiveStateMachine,
    Termination,
    Transition,
)
from grasping_control.application.classifier import ClassifierSettings, classify_grasp
from grasping_control.application.effort import AdjustmentRecord, EffortAdjuster, EffortTransport
from grasping_control.application.evidence import (
    aperture_evidence,
    command_evidence,
    Evidence,
    RULE_VERSION,
    task_evidence,
)
from grasping_control.application.policy import ADAPTIVE, PolicyDescription
from grasping_control.application.protocol import CommandHandle, OperationRefusedError
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    GraspOutcome,
    GraspRecord,
    ObservationSnapshot,
    Operation,
    OutcomeLabel,
    Stamp,
)
from grasping_control.application.selection import Selection, TaskContext
from grasping_control.application.session import GripperSession, SessionCommand
from grasping_control.application.state import SessionState
from grasping_control.sensing.calibration import SensingCalibration
from grasping_control.sensing.contact import (
    ClosingCommand,
    ContactAssessment,
    ContactMonitor,
    ContactState,
)
from grasping_control.sensing.observations import position_observation, PositionObservation
from grasping_control.sensing.retention import LossMonitor, LossState
from grasping_control.sensing.velocity import VelocityEstimate, VelocityEstimator, VelocityStatus

REQUIRED = (Operation.OPEN, Operation.GRASP, Operation.RELEASE)
HOLD_NOTE = 'the last grasp target stays commanded while observed; not a verified hold'
RECORD_SCHEMA = 'adaptive-execution-record/1'
REST_TIMEOUT_S = 0.5  # longest wait for the fingers to rest before a closing command


@dataclass(frozen=True)
class Sample:
    """One observation as the controller used it."""

    snapshot: ObservationSnapshot
    position: PositionObservation
    velocity: VelocityEstimate

    @property
    def stamp(self) -> float | None:
        """Return the observation's simulation time."""
        return self.position.stamp

    @property
    def usable(self) -> bool:
        """
        Return whether this is a valid, new observation with an uninterrupted velocity.

        A repeated stamp (no new joint state since the last period) is not
        usable: it has no velocity. It counts toward
        ``max_invalid_observations`` only once a new joint state was due
        (``_overdue``): many in a row then mean the observations stopped.
        """
        return self.position.valid and self.velocity.status not in (
            VelocityStatus.GAP,
            VelocityStatus.INVALID_INPUT,
            VelocityStatus.DUPLICATE,
        )

    def to_dict(self) -> dict[str, object]:
        """Return the values a decision rests on."""
        return {
            'stamp': self.position.stamp,
            'position': self.position.value,
            'status': self.position.status.value,
            'velocity': self.velocity.value,
            'velocity_status': self.velocity.status.value,
        }


@dataclass(frozen=True)
class Decision:
    """One controller decision with the observation it was made from."""

    kind: str
    state: AdaptiveState
    reason: str
    observation: dict[str, object] | None  # the current sample (never an earlier trial's)
    monotonic: float
    values: dict[str, object] = field(default_factory=dict)

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record."""
        return {
            'kind': self.kind,
            'state': self.state.value,
            'reason': self.reason,
            'observation': self.observation,
            'monotonic': self.monotonic,
            'values': self.values,
        }


@dataclass(frozen=True)
class AdaptiveTrial:
    """A finished adaptive trial (a PolicyTrial)."""

    record: GraspRecord
    description: PolicyDescription
    parameters: AdaptiveParameters | None
    transitions: tuple[Transition, ...]
    decisions: tuple[Decision, ...]
    adjustments: tuple[AdjustmentRecord, ...]
    termination: Termination | None
    final_state: AdaptiveState
    initial_effort: float | None
    final_effort: float | None
    series: tuple[dict[str, object], ...] = ()  # the observations used, in order
    selection: Selection | None = None
    snapshots: tuple[ObservationSnapshot, ...] = ()
    evidence: tuple[Evidence, ...] = ()

    def policy_record(self) -> dict[str, object]:
        """
        Return the structured adaptive execution record (C18).

        Observations (every new sample the controller used, in order), its
        decisions with the current sample each was made from and its rule
        and reason, the state transitions, the adjustments as requested and
        answered (an acknowledgment is a limit set, not a force), the
        initial and final parameters in native units, the termination and
        the outcome label. Application data only: no simulator ground truth
        or evaluator measurement is ever in it.
        """
        parameters = self.parameters
        outcome = self.record.outcome
        return {
            'kind': ADAPTIVE,
            'schema': RECORD_SCHEMA,
            'description': self.description.to_record(),
            'controller_id': None if parameters is None else parameters.controller_id,
            'initial_parameters': _parameters_record(parameters, self.initial_effort),
            'final_parameters': _parameters_record(parameters, self.final_effort),
            'final_state': self.final_state.value,
            'termination': None if self.termination is None else self.termination.value,
            'transitions': [t.to_dict() for t in self.transitions],
            'decisions': [d.to_dict() for d in self.decisions],
            'adjustments': [a.to_dict() for a in self.adjustments],
            'adjustment_count': len(self.adjustments),
            'initial_effort': self.initial_effort,
            'final_effort': self.final_effort,
            'effort_unit': None if parameters is None else parameters.contact_effort.unit,
            'observations': list(self.series),
            'outcome_label': None if outcome is None else outcome.label.value,
            'hold': HOLD_NOTE,
        }


@dataclass
class _Run:
    context: TaskContext
    started: Stamp = field(default_factory=Stamp.now)
    machine: AdaptiveStateMachine = field(default_factory=AdaptiveStateMachine)
    parameters: AdaptiveParameters | None = None
    calibration: SensingCalibration | None = None
    velocity: VelocityEstimator | None = None
    command_ids: list[str] = field(default_factory=list)
    results: list[CommandResult] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    decisions: list[Decision] = field(default_factory=list)
    series: list[dict[str, object]] = field(default_factory=list)
    snapshots: list[ObservationSnapshot] = field(default_factory=list)
    evidence: list[Evidence] = field(default_factory=list)
    grasp_id: str = ''
    grasp_result: CommandResult | None = None
    invalid: int = 0
    last_stamp: float | None = None
    started_monotonic: float = 0.0
    adjustments: int = 0
    last_adjustment: float | None = None  # when the last adjustment was sent
    last_applied: float | None = None  # when its answer that it was applied was seen
    adjusting_stopped: str = ''
    loss_reference: float | None = None  # where the fingers settled


class _TrialEndedError(Exception):
    """Raised inside a trial once the state machine reached a terminal state."""


class AdaptiveController:
    """Runs adaptive grasp trials on one session (a GraspPolicy)."""

    def __init__(
        self,
        session: GripperSession,
        config: AdaptiveConfig,
        calibrations: dict[str, SensingCalibration],
        effort_transport: EffortTransport,
        classifier: ClassifierSettings | None = None,
        sleep: Callable[[float], None] = time.sleep,
        clock: Callable[[], float] = time.monotonic,
        on_transition: Callable[[Transition], None] | None = None,
    ) -> None:
        """
        Bind the session, the configuration and the gateway's adjustment transport.

        ``on_transition`` is told of every state change (for a harness; it
        cannot influence the controller).
        """
        self.session = session
        self.config = config
        self.calibrations = calibrations
        self.adjuster = EffortAdjuster(session, effort_transport, clock)
        self.classifier = classifier or ClassifierSettings()
        self._sleep = sleep
        self._clock = clock
        self._on_transition = on_transition

    def with_config(self, config: AdaptiveConfig) -> AdaptiveController:
        """
        Return a controller like this one running ``config`` (05A C19).

        Same session, calibrations, adjustment transport, classifier, clocks
        and observer; used for one trial whose initial parameters a
        memory-aware decision changed. Limits, budgets, deadlines and
        recovery are whatever ``config`` states.
        """
        return AdaptiveController(
            self.session,
            config,
            self.calibrations,
            self.adjuster.transport,
            self.classifier,
            self._sleep,
            self._clock,
            self._on_transition,
        )

    def describe(self) -> PolicyDescription:
        """Return the policy's kind and the configuration's provenance (C12)."""
        return PolicyDescription(
            ADAPTIVE,
            self.config.schema,
            self.config.version,
            self.config.status,
            self.config.sha256,
            adapts_within_trial=True,
        )

    # -- the trial --------------------------------------------------------------

    def run(self, context: TaskContext) -> AdaptiveTrial:
        """Run one trial for ``context``; never raises for a refused or failed step."""
        run = _Run(context, started_monotonic=self._clock())
        self.adjuster.records.clear()
        outcome = None
        with contextlib.suppress(_TrialEndedError):
            outcome = self._attempt(run)
        if outcome is None:
            reason = run.machine.history[-1].reason if run.machine.history else 'not run'
            outcome = GraspOutcome(
                context.trial_id, OutcomeLabel.UNKNOWN, f'ended: {reason}', RULE_VERSION
            )
        return self._finish(run, outcome)

    def _attempt(self, run: _Run) -> GraspOutcome | None:
        session = self.session
        capabilities = session.get_capabilities()
        missing = [op.value for op in REQUIRED if not capabilities.supports(op)]
        if missing:
            self._end(run, Termination.UNSUPPORTED, f'the gripper does not support {missing}')
        if self.adjuster.semantic is None:
            self._end(run, Termination.UNSUPPORTED, 'this backend has no effort input')
        try:
            parameters = self.config.parameters(capabilities.gripper_id, capabilities.backend_id)
        except KeyError as error:
            self._end(run, Termination.UNSUPPORTED, str(error))
        calibration = self.calibrations.get(capabilities.gripper_id)
        if calibration is None:
            self._end(run, Termination.UNSUPPORTED, 'no sensing calibration for the gripper')
        run.parameters, run.calibration = parameters, calibration
        run.velocity = VelocityEstimator(parameters.velocity)
        plan = self._plan(run)
        for command in plan:
            try:
                session.resolver.resolve(command)
            except OperationRefusedError as refused:
                self._end(run, Termination.NOT_RUN, f'{command.command_id}: {refused}')

        self._to(run, AdaptiveState.OPENING, 'commands validated', None)
        opened = self._execute(run, plan[0])
        if opened.status is not ExecutionStatus.SUCCEEDED:
            self._command_failed(run, 'open', opened)

        self._to(run, AdaptiveState.APPROACHING, 'opened', self._last_stamp(run))
        contact = self._close(run, plan[1:-1])
        self._settle(run, contact)
        self._observe(run)
        return self._classify(run, plan[-1])

    def _plan(self, run: _Run) -> list[GraspCommand]:
        """Return open, the closing command(s) and release for the trial."""
        parameters = run.parameters
        assert parameters is not None
        trial = run.context.trial_id
        category = run.context.object_category
        opening = parameters.open_aperture(category)
        commands = [parameters.command(Operation.OPEN, f'{trial}-open', opening)]
        width = self.config.category_widths_m.get(category or '')
        margin = parameters.approach_until_margin_m
        if margin is not None and width is not None and width + margin < opening:
            commands.append(
                parameters.command(
                    Operation.MOVE,
                    f'{trial}-approach',
                    width + margin,
                    parameters.approach_speed,
                )
            )
        commands.append(
            parameters.command(
                Operation.GRASP, f'{trial}-grasp', parameters.close_target_aperture_m
            )
        )
        commands.append(parameters.command(Operation.RELEASE, f'{trial}-release', opening))
        return commands

    # -- closing ----------------------------------------------------------------

    def _close(self, run: _Run, closings: list[GraspCommand]) -> ContactAssessment | None:
        """Execute the closing command(s); return the potential contact, if any."""
        for index, command in enumerate(closings):
            final = index == len(closings) - 1
            if index:
                self._to(
                    run,
                    AdaptiveState.APPROACHING,
                    'the approach reached its target in free motion: contact speed',
                    self._last_stamp(run),
                )
            start = self._at_rest(run)
            handle = self._submit(run, command)
            assert isinstance(handle, SessionCommand)
            native = handle.resolved.native
            assert run.calibration is not None and run.parameters is not None
            assert start.position.value is not None
            monitor = ContactMonitor(
                run.calibration,
                ClosingCommand(
                    start.position.value,
                    native.position,
                    abs(native.speed or 0.0) or 1e-9,
                    start.stamp,
                ),
                run.parameters.contact,
            )
            contact: ContactAssessment | None = None
            last: ContactAssessment | None = None
            while not handle.done():
                sample = self._step(run)
                last = monitor.update(sample.position, sample.velocity)
                if contact is None and last.state is ContactState.POTENTIAL_CONTACT:
                    contact = last
                    self._decide(
                        run,
                        'potential_contact',
                        last.reason,
                        sample,
                        detector=(None if last.detector is None else last.detector.value),
                    )
                    self._to(run, AdaptiveState.POTENTIAL_CONTACT, last.reason, sample.stamp)
            result = handle.result()
            assert result is not None
            run.results.append(result)
            if command.operation is Operation.GRASP:
                run.grasp_id, run.grasp_result = command.command_id, result
            if contact is None and not _completed(result):
                self._command_failed(run, command.command_id, result)
            if contact is not None and command.operation is Operation.MOVE:
                # Wider than declared: touched during the approach. No grasp is
                # started under load, and a move cannot have its effort adjusted.
                reason = 'potential contact during the free-motion approach (a move)'
                self._end(run, Termination.CONTACT_DURING_APPROACH, reason, run.last_stamp)
            if contact is not None:
                return contact
            sample = self._sample(run)
            last = monitor.update(sample.position, sample.velocity)
            if not _completed(result):
                self._command_failed(run, command.command_id, result)
            stopped_short = (
                command.operation is Operation.GRASP
                and result.stalled is True
                and last.state not in (ContactState.AT_CLOSED_STOP, ContactState.AT_TARGET)
            )
            if stopped_short:
                reason = 'the gateway reported a stall short of the target and the closed stop'
                self._decide(run, 'potential_contact', reason, sample, detector='gateway_stall')
                self._to(run, AdaptiveState.POTENTIAL_CONTACT, reason, sample.stamp)
                return last
            if last.state is ContactState.AT_CLOSED_STOP or final:
                self._decide(run, 'no_contact', last.reason, sample)
                self._end(run, Termination.NO_CONTACT, last.reason, sample.stamp)
        return None  # not reached: the last closing ends the trial or finds contact

    def _at_rest(self, run: _Run) -> Sample:
        """
        Return a valid sample once the fingers rest, the start of a closing command.

        The previous command's result can arrive while the fingers still
        settle (an overshoot of tens of micrometres). A start taken then
        lets the stall detector count that settling as motion and a slow
        trajectory start as a stall, a false contact. The fingers must stay
        within the stall tolerance for the stall window; after
        ``REST_TIMEOUT_S`` the closing starts anyway, recorded as a decision.
        """
        parameters = run.parameters
        assert parameters is not None
        tolerance = parameters.contact.stall_motion_tolerance
        span = parameters.contact.stall_window_s
        deadline = self._clock() + REST_TIMEOUT_S
        window: list[tuple[float, float]] = []
        sample = self._sample(run)
        while True:
            if sample.stamp is None or sample.position.value is None:
                window.clear()
            elif not window or sample.stamp > window[-1][0]:
                window.append((sample.stamp, sample.position.value))
                window = [(t, p) for t, p in window if t >= sample.stamp - span - 1e-9]
                positions = [p for _, p in window]
                if (
                    sample.stamp - window[0][0] >= span - 1e-9
                    and max(positions) - min(positions) <= tolerance
                ):
                    return sample
            if self._clock() >= deadline and sample.position.value is not None:
                self._decide(
                    run,
                    'start_not_at_rest',
                    f'the fingers did not rest within {tolerance} {sample.position.unit} for '
                    f'{span} s in {REST_TIMEOUT_S} s; closing from the current position',
                    sample,
                )
                return sample
            sample = self._step(run)

    def _settle(self, run: _Run, contact: ContactAssessment | None) -> None:
        """Wait until the fingers rest (``settle_s`` within the stall tolerance)."""
        parameters = run.parameters
        assert parameters is not None
        tolerance = parameters.contact.stall_motion_tolerance
        window: list[tuple[float, float]] = []
        while True:
            sample = self._step(run)
            if sample.stamp is None or sample.position.value is None:
                window.clear()
                continue
            window.append((sample.stamp, sample.position.value))
            window = [(s, p) for s, p in window if s >= sample.stamp - parameters.settle_s]
            covered = window[0][0] <= sample.stamp - parameters.settle_s + 1e-9
            positions = [p for _, p in window]
            if (
                len(window) > 1
                and max(positions) - min(positions) <= tolerance
                and (
                    covered
                    or sample.stamp - window[0][0] >= parameters.settle_s - parameters.period_s
                )
            ):
                run.loss_reference = sample.position.value
                self._decide(
                    run,
                    'settled',
                    f'within {tolerance} {sample.position.unit} for {parameters.settle_s} s',
                    sample,
                    first_contact=None if contact is None else contact.first_contact_stamp,
                )
                self._to(run, AdaptiveState.OBSERVING, 'fingers settled', sample.stamp)
                return

    # -- observing --------------------------------------------------------------

    def _observe(self, run: _Run) -> None:
        """Watch the window; end on a potential loss (no release, no re-grasp)."""
        parameters, calibration = run.parameters, run.calibration
        assert parameters is not None and calibration is not None
        assert run.loss_reference is not None
        loss = LossMonitor(calibration, run.loss_reference, parameters.loss)
        end = self._clock() + parameters.window_s
        if abs(parameters.hold_effort.value - parameters.contact_effort.value) < 1e-12:
            self._decide(
                run,
                'retain',
                'the hold effort is the contact effort: no effort rule applies; '
                'parameters retained',
                None,
            )
            run.adjusting_stopped = 'no rule'
        # An adjustment in flight when the window ends is waited for (bounded
        # by its deadline: poll ends it then).
        while self._clock() < end or run.machine.state is AdaptiveState.ADJUSTING:
            sample = self._step(run)
            run.snapshots.append(sample.snapshot)
            assessment = loss.update(sample.position, sample.velocity)
            if assessment.state is LossState.POTENTIAL_LOSS:
                self._decide(run, 'potential_loss', assessment.reason, sample)
                self._end(run, Termination.POTENTIAL_LOSS, assessment.reason, sample.stamp)
            if run.machine.state is AdaptiveState.ADJUSTING:
                self._adjustment_answer(run, sample)
            elif self._clock() < end:
                self._effort_rule(run, sample)

    def _effort_rule(self, run: _Run, sample: Sample) -> None:
        """
        Apply the contact-confirmed hold rule (C16): move the limit toward the hold effort.

        Applies only after a potential contact was confirmed and the fingers
        settled (OBSERVING), and only from a usable current observation.
        Each adjustment moves at most ``max_step`` toward ``hold.effort``,
        within ``effort_range``, at least ``min_interval_s`` after the
        previous one (after it was sent, or, with ``adjustment_interval_from:
        applied``, after its applied answer was seen), at most
        ``max_adjustments`` times. Nothing else
        changes the effort: not UNKNOWN retention, not finger motion (which
        is not slip), not an earlier trial.
        """
        parameters = run.parameters
        assert parameters is not None
        if run.adjusting_stopped or not sample.usable:
            return
        current = self.adjuster.current_effort(run.grasp_id)
        if current is None:
            return  # unknown: an unanswered adjustment ends the trial (poll)
        target = parameters.hold_effort.value
        if abs(target - current) < 1e-12:
            return
        if run.adjustments >= parameters.max_adjustments:
            run.adjusting_stopped = 'budget exhausted'
            self._decide(
                run,
                'budget_exhausted',
                f'{run.adjustments} adjustments made (maximum {parameters.max_adjustments}); '
                f'the limit stays {current}',
                sample,
            )
            return
        now = self._clock()
        previous = (
            run.last_applied
            if parameters.interval_from == INTERVAL_APPLIED
            else run.last_adjustment
        )
        if previous is not None and now - previous < parameters.min_interval_s:
            return
        step = max(-parameters.max_step, min(parameters.max_step, target - current))
        requested = max(parameters.effort_min, min(parameters.effort_max, current + step))
        reason = (
            f'contact confirmed and fingers settled: {current} -> {requested} '
            f'{parameters.contact_effort.unit} toward the hold effort {target}'
        )
        self._decide(
            run,
            'adjust',
            reason,
            sample,
            rule='contact_hold_effort',
            current=current,
            requested=requested,
            target=target,
        )
        self._to(run, AdaptiveState.ADJUSTING, reason, sample.stamp)
        run.adjustments += 1
        run.last_adjustment = now
        try:
            self.adjuster.request(
                run.grasp_id, parameters.effort(requested), parameters.adjustment_deadline_s
            )
        except OperationRefusedError as refused:
            run.adjusting_stopped = f'not sent: {refused}'
            self._decide(run, 'adjustment_not_sent', str(refused), sample)
            self._to(run, AdaptiveState.OBSERVING, 'adjustment not sent', sample.stamp)
            return
        self._adjustment_answer(run, sample)

    def _adjustment_answer(self, run: _Run, sample: Sample) -> None:
        """Handle the answer to the adjustment in flight, if it arrived."""
        record = self.adjuster.records[-1]
        result = record.result
        if result is None:
            return
        if result.code is Code.DEADLINE_EXPIRED:
            self._decide(run, 'communication_failure', result.message, sample)
            self._end(
                run,
                Termination.COMMUNICATION_FAILURE,
                f'adjustment {record.request.adjustment_id}: {result.message}',
                sample.stamp,
            )
        if result.applied:
            # Set, not measured: the force, grip and retention stay unknown.
            # Seen no earlier than the gateway applied it, so an interval timed
            # from here is never shorter than the gateway's own.
            run.last_applied = self._clock()
            self._decide(
                run,
                'adjustment_applied',
                f'limit set to {result.applied_effort} (an acknowledgment, not a force)',
                sample,
                latency_s=result.latency_s,
            )
            self._to(run, AdaptiveState.OBSERVING, 'adjustment applied', sample.stamp)
            return
        run.adjusting_stopped = f'refused: {result.code.value}'
        self._decide(run, 'adjustment_refused', f'{result.code.value}: {result.message}', sample)
        self._to(run, AdaptiveState.OBSERVING, 'adjustment refused', sample.stamp)

    # -- classification and endings -----------------------------------------------

    def _classify(self, run: _Run, release: GraspCommand) -> GraspOutcome:
        stale = [s for s in run.snapshots if not s.observation['aperture'].current]
        if stale:
            run.errors.append(
                f'aperture not current in {len(stale)} of {len(run.snapshots)} '
                'observation-window samples'
            )
        assert run.grasp_result is not None
        run.evidence = [
            command_evidence(run.grasp_result),
            aperture_evidence(run.snapshots),
            task_evidence(_strings(run.context.to_record())),
        ]
        outcome = classify_grasp(run.context.trial_id, run.evidence, self.classifier)
        self._end(
            run,
            Termination.WINDOW_ELAPSED,
            'observed over the window',
            run.last_stamp,
            raise_=False,
        )
        if run.context.release_after:
            run.command_ids.append(release.command_id)
            try:
                released = self._wait(run, self.session.submit(release), release)
            except OperationRefusedError as refused:
                run.errors.append(f'release refused: {refused}')
            else:
                run.results.append(released)
                if released.status is not ExecutionStatus.SUCCEEDED:
                    run.errors.append(f'release: {released.status.value}')
        return outcome

    def _command_failed(self, run: _Run, step: str, result: CommandResult) -> None:
        reason = f'{step} did not complete ({result.status.value})'
        if result.reason:
            reason += f': {result.reason}'
        if self.session.engaged:
            reason += '; the grip is kept (no automatic release)'
        if self.session.state.state is SessionState.RECOVERY_REQUIRED:
            run.errors.append(f'recovery required: {self.session.state.recovery_reason}')
            self._end(run, Termination.EXECUTION_UNRESOLVED, reason, run.last_stamp)
        self._end(run, Termination.COMMAND_FAILED, reason, run.last_stamp)

    def _end(
        self,
        run: _Run,
        termination: Termination,
        reason: str,
        stamp: float | None = None,
        raise_: bool = True,
    ) -> None:
        transition = run.machine.end(termination, reason, stamp, self._clock())
        self._notify(transition)
        if termination is not Termination.WINDOW_ELAPSED:
            run.errors.append(transition.reason)
        if raise_:
            raise _TrialEndedError

    def _to(self, run: _Run, state: AdaptiveState, reason: str, stamp: float | None) -> None:
        self._notify(run.machine.to(state, reason, stamp, self._clock()))

    def _notify(self, transition: Transition) -> None:
        if self._on_transition is not None:
            self._on_transition(transition)

    def _decide(
        self, run: _Run, kind: str, reason: str, sample: Sample | None, **values: object
    ) -> None:
        run.decisions.append(
            Decision(
                kind,
                run.machine.state,
                reason,
                None if sample is None else sample.to_dict(),
                self._clock(),
                dict(values),
            )
        )

    # -- commands and observations -------------------------------------------------

    def _submit(self, run: _Run, command: GraspCommand) -> CommandHandle:
        run.command_ids.append(command.command_id)
        try:
            return self.session.submit(command)
        except OperationRefusedError as refused:
            if refused.result is not None:
                run.results.append(refused.result)
            run.errors.append(f'{command.command_id} refused: {refused}')
            if self.session.state.state is SessionState.RECOVERY_REQUIRED:
                self._end(run, Termination.EXECUTION_UNRESOLVED, str(refused), run.last_stamp)
            self._end(run, Termination.COMMAND_FAILED, str(refused), run.last_stamp)
            raise  # not reached

    def _execute(self, run: _Run, command: GraspCommand) -> CommandResult:
        handle = self._submit(run, command)
        result = self._wait(run, handle, command)
        run.results.append(result)
        return result

    def _wait(self, run: _Run, handle: CommandHandle, command: GraspCommand) -> CommandResult:
        while not handle.done():
            self._step(run)
        result = handle.result()
        assert result is not None
        return result

    def _step(self, run: _Run) -> Sample:
        """Wait one period, then take and check the current observation."""
        assert run.parameters is not None
        self._sleep(run.parameters.period_s)
        if run.machine.ended:  # only the release after the window: no more decisions
            return self._sample(run)
        if self._clock() - run.started_monotonic > run.parameters.max_duration_s:
            self._end(
                run,
                Termination.MAX_DURATION,
                f'the trial exceeded {run.parameters.max_duration_s} s',
                run.last_stamp,
            )
        self.adjuster.poll(self._clock())
        sample = self._sample(run)
        if sample.usable:
            run.invalid = 0
        elif not _overdue(sample, run.parameters.period_s):
            pass  # no new joint state yet, and none due: the simulation has not moved on
        else:
            run.invalid += 1
            if run.invalid > run.parameters.max_invalid_observations:
                reason = (
                    f'{run.invalid} consecutive unusable observations '
                    f'({sample.position.status.value}, {sample.velocity.status.value})'
                )
                self._decide(run, 'invalid_observations', reason, sample)
                self._end(run, Termination.INVALID_OBSERVATIONS, reason, sample.stamp)
        return sample

    def _sample(self, run: _Run) -> Sample:
        assert run.calibration is not None and run.velocity is not None
        snapshot = self.session.get_observations()
        position = position_observation(snapshot, run.calibration)
        velocity = run.velocity.update(position)
        sample = Sample(snapshot, position, velocity)
        if position.stamp is not None and position.stamp != run.last_stamp:
            run.last_stamp = position.stamp
            run.series.append(sample.to_dict())
        return sample

    def _last_stamp(self, run: _Run) -> float | None:
        return run.last_stamp

    # -- the record ---------------------------------------------------------------

    def _finish(self, run: _Run, outcome: GraspOutcome) -> AdaptiveTrial:
        capabilities = self.session.get_capabilities()
        parameters = run.parameters
        description = self.describe()
        initial = None if parameters is None else parameters.contact_effort.value
        final = initial
        if run.grasp_id:
            known = self.adjuster.current_effort(run.grasp_id)
            final = known if known is not None or self.adjuster.records else initial
            if known is None and self.adjuster.records:
                final = None  # unknown after an unanswered adjustment
        provenance = {
            'policy': ADAPTIVE,
            'config_schema': self.config.schema,
            'config_version': self.config.version,
            'config_status': self.config.status,
            'config_sha256': self.config.sha256,
            'sensing_calibration': self.config.sensing_calibration,
            'classifier_rule_version': outcome.rule_version,
            'hold': HOLD_NOTE,
        }
        record = GraspRecord(
            run.context.trial_id,
            capabilities.gripper_id,
            capabilities.backend_id,
            None if parameters is None else f'adaptive:{parameters.controller_id}',
            self.config.version,
            _strings(run.context.to_record()),
            tuple(run.command_ids),
            tuple(run.results),
            outcome,
            run.started,
            Stamp.now(),
            errors=tuple(run.errors),
            provenance=provenance,
            declarations=run.context.declarations(),
        )
        return AdaptiveTrial(
            record,
            description,
            parameters,
            tuple(run.machine.history),
            tuple(run.decisions),
            tuple(self.adjuster.records),
            run.machine.termination,
            run.machine.state,
            initial,
            final,
            tuple(run.series),
            None,
            tuple(run.snapshots),
            tuple(run.evidence),
        )


def _parameters_record(
    parameters: AdaptiveParameters | None, effort: float | None
) -> dict[str, object] | None:
    """Return the trial's parameters in native units (``effort`` None: unknown)."""
    if parameters is None:
        return None
    return {
        'approach_speed': parameters.approach_speed.value,
        'approach_until_margin_m': parameters.approach_until_margin_m,
        'contact_speed': parameters.contact_speed.value,
        'speed_unit': parameters.contact_speed.unit,
        'effort': effort,
        'hold_effort': parameters.hold_effort.value,  # the target holding effort
        'effort_unit': parameters.contact_effort.unit,
        'effort_quantity': parameters.contact_effort.quantity,
    }


def decisions_use_current_observations(record: dict[str, object]) -> list[str]:
    """
    Return the decisions of an execution record not made from a current sample.

    Every decision the controller makes carries the sample it was made
    from, taken in that same period; here it must be one of the trial's own
    samples (by stamp), never another trial's or a remembered one.
    """
    series = record.get('observations')
    decisions = record.get('decisions')
    assert isinstance(series, list) and isinstance(decisions, list)
    stamps = [o['stamp'] for o in series]
    problems = []
    for index, decision in enumerate(decisions):
        observation = decision['observation']
        if observation is None:
            continue  # a configuration-only decision (retain)
        stamp = observation['stamp']
        if stamp is None:
            problems.append(f'decision {index} ({decision["kind"]}) has no stamp')
        elif stamp not in stamps:
            problems.append(f'decision {index} ({decision["kind"]}) uses a foreign sample')
    return problems


def _overdue(sample: Sample, period_s: float) -> bool:
    """
    Return whether an unusable ``sample`` shows a missing observation.

    Invalid, stale, out-of-range and gap samples always do. A repeated
    stamp does only once the node's clock has moved at least one sampling
    period past it, i.e. a newer joint state was due. Observations are
    stamped, checked for staleness and differentiated in simulation time;
    a repeated stamp whose age has not reached a period means the
    simulation itself has not advanced (it ran slower than wall time, was
    descheduled or paused), not that its observations were lost. Counting
    those against the limit turned a CI scheduling stall of about 0.1 s of
    wall time into ``invalid_observations`` (04E). A stopped stream on a
    running clock still ages every poll and is counted as before; a stopped
    clock is bounded by the command deadlines and ``max_duration_s``
    (monotonic time).
    """
    if sample.velocity.status is not VelocityStatus.DUPLICATE:
        return True
    age = sample.position.age
    return age is None or age >= period_s - 1e-9


def _completed(result: CommandResult) -> bool:
    """Return whether a grasp completed: reached its target, or stopped on its own."""
    if result.status is ExecutionStatus.SUCCEEDED:
        return True
    return result.status is ExecutionStatus.ABORTED and result.stalled is True


def _strings(data: dict[str, object]) -> dict[str, str]:
    return {key: '' if value is None else str(value) for key, value in data.items()}

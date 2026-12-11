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
"""The adaptive controller: contact-aware closing, the effort rule, endings (04B C15-C17)."""

from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path

from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.adjustment import Code, EffortAdjustmentRequest, EffortAdjustmentResult
from grasping_control.application.adaptive import AdaptiveController, AdaptiveTrial
from grasping_control.application.adaptive_config import AdaptiveConfig, load_adaptive_config
from grasping_control.application.adaptive_state import AdaptiveState, Termination, Transition
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.policy import ADAPTIVE, GraspPolicy
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GripperSession
from grasping_control.application.testing import (
    FakeEffortTransport,
    FakeObservations,
    KinematicGripper,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_control.sensing.calibration import load_calibrations
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
ADAPTIVE_CONFIG = load_adaptive_config(CATALOG, CONFIG / 'adaptive_controllers_seed.yaml', CONFIG)
CALIBRATIONS = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
GRIPPERS = pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])
S = AdaptiveState


def _mappings(
    name: str,
) -> tuple[Callable[[float], float], Callable[[float], tuple[tuple[str, ...], tuple[float, ...]]]]:
    if name == 'franka_hand':
        joints = ('finger_joint1', 'finger_joint2')
        return (lambda finger: 2.0 * finger), (lambda a: (joints, (a / 2.0, a / 2.0)))
    adapter = create_adapter(CATALOG, name, 'trajectory', CONFIG)
    assert isinstance(adapter, RobotiqAdapter) and adapter.calibration is not None
    calibration = adapter.calibration
    return (
        lambda driver: calibration.opening(min(driver, calibration.closed_angle)),
        lambda a: (('left_driver_joint',), (calibration.driver_angle(a),)),
    )


@dataclass
class Rig:
    """A session on a kinematic gripper, driven by the controller's own sleep."""

    gripper: KinematicGripper
    session: GripperSession
    controller: AdaptiveController
    effort: FakeEffortTransport
    observations: FakeObservations
    transitions: list[Transition]
    frozen: bool = False
    freeze_after: float | None = None  # s after OBSERVING starts
    lose_after: float | None = None  # s after OBSERVING starts
    observing_since: float | None = None
    pause_at: float | None = None  # simulation time at which the simulation pauses
    pause_for: float = 0.0  # s of wall time the simulation stays paused
    paused: float = 0.0  # s of wall time spent paused so far (the controller's clock runs on)

    def run(self, **context: object) -> AdaptiveTrial:
        return self.controller.run(TaskContext.from_mapping({'trial_id': 'trial-1', **context}))

    def since_observing(self) -> float | None:
        if self.observing_since is None:
            return None
        return self.observations.time - self.observing_since


def configured(name: str, changes: dict[str, object]) -> AdaptiveConfig:
    config = ADAPTIVE_CONFIG
    base = config.parameters(name, 'trajectory')
    parameters = replace(base, **changes)  # type: ignore[arg-type]
    return replace(config, controllers={**config.controllers, (name, 'trajectory'): parameters})


def rig(
    name: str,
    width: float | None = 0.05,
    backend: str = 'trajectory',
    effort: FakeEffortTransport | None = None,
    **changes: object,
) -> Rig:
    config = configured(name, changes) if changes else ADAPTIVE_CONFIG
    observations = FakeObservations(time=10.0)
    aperture_of, joint_state = _mappings(name)
    gripper = KinematicGripper(
        observations=observations,
        aperture_of=aperture_of,
        joint_state=joint_state,
        object_width_m=width,
        aperture_m=0.04,
    )
    gripper.publish()
    session = create_session(CATALOG, name, backend, gripper, observations, config_dir=CONFIG)
    session.clock = lambda: observations.time + the.paused
    transitions: list[Transition] = []
    transport = effort or FakeEffortTransport()

    def sleep(dt: float) -> None:
        if (
            the.pause_at is not None
            and observations.time >= the.pause_at
            and the.paused < the.pause_for - 1e-9
        ):
            the.paused += dt  # wall time passes; simulation time and the joint state do not
            session.poll()
            return
        elapsed = the.since_observing()
        if the.lose_after is not None and elapsed is not None and elapsed >= the.lose_after:
            gripper.lose_object()
        if the.freeze_after is not None and elapsed is not None:
            the.frozen = the.frozen or elapsed >= the.freeze_after
        if the.frozen:
            observations.time += dt  # the joint state stops arriving
        else:
            gripper.advance(dt)
        session.poll()

    def seen(transition: Transition) -> None:
        transitions.append(transition)
        if transition.target is S.OBSERVING and the.observing_since is None:
            the.observing_since = observations.time

    controller = AdaptiveController(
        session,
        config,
        CALIBRATIONS,
        transport,
        sleep=sleep,
        clock=lambda: observations.time + the.paused,
        on_transition=seen,
    )
    the = Rig(gripper, session, controller, transport, observations, transitions)
    return the


def states(trial: AdaptiveTrial) -> list[AdaptiveState]:
    return [t.target for t in trial.transitions]


def operations(trial: AdaptiveTrial) -> list[str]:
    return [r.request.operation.value for r in trial.record.results]


@GRIPPERS
def test_a_grasp_on_an_object_runs_the_state_sequence(name: str) -> None:
    the = rig(name)
    trial = the.run(object_category='medium')
    assert states(trial) == [
        S.OPENING,
        S.APPROACHING,
        S.POTENTIAL_CONTACT,
        S.OBSERVING,
        S.COMPLETED,
    ]
    assert trial.termination is Termination.WINDOW_ELAPSED
    assert trial.record.command_ids == ('trial-1-open', 'trial-1-grasp')
    contact = next(d for d in trial.decisions if d.kind == 'potential_contact')
    assert contact.values['detector'] in ('stall', 'velocity_drop')
    assert contact.observation is not None and contact.observation['stamp'] is not None
    assert [d.kind for d in trial.decisions] == ['potential_contact', 'settled', 'retain']
    assert trial.adjustments == () and the.effort.requests == []
    assert trial.record.outcome is not None
    # The seed changes nothing: the frozen conventional effort throughout.
    assert trial.initial_effort == trial.final_effort
    stamps = [t.monotonic for t in trial.transitions]
    assert stamps == sorted(stamps)
    assert the.transitions == list(trial.transitions)


@GRIPPERS
def test_an_empty_closure_is_no_contact_and_nothing_is_regrasped(name: str) -> None:
    trial = rig(name, width=None).run()
    assert trial.final_state is S.COMPLETED
    assert trial.termination is Termination.NO_CONTACT
    assert operations(trial) == ['open', 'grasp']
    assert S.POTENTIAL_CONTACT not in states(trial)


@GRIPPERS
def test_the_speed_changes_only_in_free_motion(name: str) -> None:
    # The frozen speed is the Franka's maximum: the contact speed is the slower.
    frozen = ADAPTIVE_CONFIG.parameters(name, 'trajectory').approach_speed
    slow = replace(frozen, value=frozen.value / 2.0)
    the = rig(name, width=0.03, approach_until_margin_m=0.01, contact_speed=slow)
    trial = the.run(object_category='small')  # declared up to 40 mm: slower from 50 mm
    assert trial.record.command_ids == ('trial-1-open', 'trial-1-approach', 'trial-1-grasp')
    approach, grasp = trial.record.results[1:]
    assert approach.request.operation.value == 'move'  # no object expected
    assert approach.reached_goal and not approach.stalled  # free motion
    assert approach.resolved is not None and grasp.resolved is not None
    assert approach.resolved.aperture_m == pytest.approx(0.05)
    assert approach.resolved.native.speed is not None
    assert grasp.resolved.native.speed is not None
    assert approach.resolved.native.speed == pytest.approx(2.0 * grasp.resolved.native.speed)
    assert states(trial)[:3] == [S.OPENING, S.APPROACHING, S.APPROACHING]
    assert trial.termination is Termination.WINDOW_ELAPSED


# Native overshoot after the opening: twice the stall tolerance.
OVERSHOOT = {'franka_hand': 1.0e-4, 'robotiq_2f85': 5.0e-3}


@GRIPPERS
def test_a_settling_start_and_a_slow_trajectory_start_are_not_a_contact(name: str) -> None:
    # Found on development scenarios: the opening's result arrived while the
    # fingers still settled, and the approach's trajectory started later than
    # the stall window: the stall detector saw a false contact in free motion.
    frozen = ADAPTIVE_CONFIG.parameters(name, 'trajectory').approach_speed
    slow = replace(frozen, value=frozen.value / 2.0)
    the = rig(name, width=0.03, approach_until_margin_m=0.01, contact_speed=slow)
    the.gripper.overshoot = OVERSHOOT[name]
    the.gripper.start_delay_s = 0.08
    trial = the.run(object_category='small')
    assert trial.termination is Termination.WINDOW_ELAPSED
    assert trial.record.command_ids == ('trial-1-open', 'trial-1-approach', 'trial-1-grasp')
    kinds = [d.kind for d in trial.decisions]
    assert kinds.count('potential_contact') == 1  # on the object, during the grasp
    assert 'start_not_at_rest' not in kinds


@GRIPPERS
def test_contact_during_the_approach_starts_no_new_trajectory(name: str) -> None:
    the = rig(name, width=0.075, approach_until_margin_m=0.01)
    trial = the.run(object_category='medium')  # wider than declared: contact at 75 mm
    assert trial.record.command_ids == ('trial-1-open', 'trial-1-approach')
    assert S.POTENTIAL_CONTACT in states(trial)
    assert trial.termination is Termination.CONTACT_DURING_APPROACH
    assert trial.final_state is S.COMPLETED
    assert not the.session.engaged  # a move: nothing was grasped


@GRIPPERS
def test_a_potential_loss_ends_the_trial_without_release(name: str) -> None:
    the = rig(name)
    the.lose_after = 0.3
    trial = the.run(object_category='medium', release_after=True)
    assert trial.final_state is S.RECOVERY_REQUIRED
    assert trial.termination is Termination.POTENTIAL_LOSS
    assert operations(trial) == ['open', 'grasp']  # no release, no re-grasp
    loss = trial.decisions[-1]
    assert loss.kind == 'potential_loss' and loss.observation is not None


@GRIPPERS
def test_unusable_observations_end_the_trial(name: str) -> None:
    the = rig(name, max_invalid_observations=5)
    the.freeze_after = 0.2
    trial = the.run(release_after=True)
    assert trial.final_state is S.RECOVERY_REQUIRED
    assert trial.termination is Termination.INVALID_OBSERVATIONS
    assert 'consecutive unusable observations' in trial.decisions[-1].reason
    assert operations(trial) == ['open', 'grasp']


@GRIPPERS
@pytest.mark.parametrize('pause_at', [10.15, 10.6])  # during the approach; after contact
def test_a_paused_simulation_is_not_a_loss_of_observations(name: str, pause_at: float) -> None:
    # 04E: the CI failure. The simulation stops advancing (descheduled or
    # paused) for longer than max_invalid_observations polls of wall time:
    # the same joint state is read again and again, but simulation time has
    # not moved on, so no observation is missing. Before the fix this ended
    # the trial with invalid_observations (11 consecutive, measured, duplicate).
    the = rig(name, max_invalid_observations=5)
    the.pause_at, the.pause_for = pause_at, 0.3  # 30 polls of 0.01 s
    trial = the.run(object_category='medium')
    assert trial.termination is Termination.WINDOW_ELAPSED, trial.decisions[-1].reason
    assert the.paused == pytest.approx(0.3)
    assert trial.final_state is S.COMPLETED
    assert not any(d.kind == 'invalid_observations' for d in trial.decisions)


@GRIPPERS
def test_a_stream_stopped_on_a_running_clock_still_ends_the_trial_early(name: str) -> None:
    # The counterpart: the clock runs, the joint state does not arrive. Each
    # repeated stamp is overdue and counts; the limit holds at the same number
    # of polls as before the fix.
    the = rig(name, max_invalid_observations=5)
    the.freeze_after = 0.2
    trial = the.run(release_after=True)
    assert trial.termination is Termination.INVALID_OBSERVATIONS
    assert trial.decisions[-1].reason.startswith('6 consecutive unusable observations')


def test_the_trial_duration_is_bounded() -> None:
    trial = rig('franka_hand', max_duration_s=0.3).run()
    assert trial.termination is Termination.MAX_DURATION
    assert trial.final_state is S.RECOVERY_REQUIRED


def test_a_backend_without_effort_input_is_unsupported() -> None:
    trial = rig('franka_hand', backend='parallel_gripper').run()
    assert trial.termination is Termination.UNSUPPORTED
    assert trial.record.command_ids == ()


def test_the_adaptive_controller_is_a_policy() -> None:
    policy: GraspPolicy = rig('franka_hand').controller
    description = policy.describe()
    assert description.kind == ADAPTIVE and description.adapts_within_trial
    assert not description.uses_memory
    assert description.config_sha256 == ADAPTIVE_CONFIG.sha256


# -- the effort rule (C16) ------------------------------------------------------

HOLD = {'franka_hand': (20.0, 40.0, 10.0), 'robotiq_2f85': (2.5, 4.5, 1.0)}  # contact, hold, step


def _hold(name: str, **changes: object) -> dict[str, object]:
    _, hold, step = HOLD[name]
    base = ADAPTIVE_CONFIG.parameters(name, 'trajectory')
    return {
        'hold_effort': replace(base.hold_effort, value=hold),
        'effort_range': None,
        'max_step': step,
        'effort_max': max(hold, base.effort_max),
        **changes,
    }


def _adaptive(name: str, effort: FakeEffortTransport | None = None, **changes: object) -> Rig:
    settings = {k: v for k, v in _hold(name, **changes).items() if k != 'effort_range'}
    return rig(name, 0.05, 'trajectory', effort, **settings)


@GRIPPERS
def test_contact_confirmed_hold_effort_in_bounded_steps(name: str) -> None:
    contact, hold, step = HOLD[name]
    the = _adaptive(name)
    trial = the.run(object_category='medium')
    requested = [r.requested_effort for r in the.effort.requests]
    assert requested == [contact + step, contact + 2 * step]  # one step at a time
    assert [r.request.expected_effort for r in trial.adjustments] == [contact, contact + step]
    assert trial.final_effort == hold and trial.initial_effort == contact
    assert states(trial).count(S.ADJUSTING) == 2
    assert trial.termination is Termination.WINDOW_ELAPSED
    adjusts = [d for d in trial.decisions if d.kind == 'adjust']
    assert all(d.values['rule'] == 'contact_hold_effort' for d in adjusts)
    assert all(d.observation is not None for d in adjusts)  # the current sample
    settled = next(d for d in trial.decisions if d.kind == 'settled')
    assert settled.monotonic <= adjusts[0].monotonic  # only after contact and settling
    gap = adjusts[1].monotonic - adjusts[0].monotonic
    parameters = the.controller.config.parameters(name, 'trajectory')
    assert gap >= parameters.min_interval_s - 1e-9
    assert all(r.request.unit == parameters.contact_effort.unit for r in trial.adjustments)
    assert the.effort.requests[0].command_id == 'trial-1-grasp'


@GRIPPERS
def test_the_adjustment_budget_is_bounded(name: str) -> None:
    contact, _, step = HOLD[name]
    trial = _adaptive(name, max_adjustments=1).run(object_category='medium')
    assert len(trial.adjustments) == 1 and trial.final_effort == contact + step
    assert any(d.kind == 'budget_exhausted' for d in trial.decisions)
    assert trial.termination is Termination.WINDOW_ELAPSED  # an exhausted budget is not an error


def test_no_adjustment_without_contact() -> None:
    the = _adaptive('franka_hand')
    trial = rig('franka_hand', width=None, effort=the.effort).run()
    assert trial.termination is Termination.NO_CONTACT and the.effort.requests == []


@dataclass
class Refusing:
    """Answers every adjustment with one code."""

    code: Code
    requests: list[EffortAdjustmentRequest] = field(default_factory=list)

    def adjust(
        self,
        request: EffortAdjustmentRequest,
        done: Callable[[EffortAdjustmentResult], None],
    ) -> None:
        self.requests.append(request)
        done(EffortAdjustmentResult(request.adjustment_id, self.code, 'refused'))


def test_a_refused_adjustment_stops_adjusting_but_not_the_trial() -> None:
    transport = Refusing(Code.CONFLICT)
    the = _adaptive('franka_hand', effort=transport)  # type: ignore[arg-type]
    trial = the.run(object_category='medium')
    assert len(transport.requests) == 1  # never retried
    assert trial.termination is Termination.WINDOW_ELAPSED
    assert trial.final_effort == HOLD['franka_hand'][0]  # unchanged
    assert any(d.kind == 'adjustment_refused' for d in trial.decisions)


def test_an_unanswered_adjustment_is_a_communication_failure() -> None:
    silent = FakeEffortTransport(auto=False)
    the = _adaptive('franka_hand', effort=silent, adjustment_deadline_s=0.2)
    trial = the.run(object_category='medium', release_after=True)
    assert trial.termination is Termination.COMMUNICATION_FAILURE
    assert trial.final_state is S.RECOVERY_REQUIRED
    assert trial.final_effort is None  # the limit is unknown
    assert operations(trial) == ['open', 'grasp']  # no release


def test_finger_motion_alone_changes_nothing() -> None:
    # The seed (hold = contact) under small finger motion: still no request.
    the = rig('franka_hand')
    trial = the.run(object_category='medium')
    assert the.effort.requests == [] and trial.final_effort == trial.initial_effort

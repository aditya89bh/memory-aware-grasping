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
"""The adaptive controller: contact-aware closing and its endings (04B C15, C17)."""

from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

from grasping_control.adapters.robotiq import RobotiqAdapter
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
ADAPTIVE_CONFIG = load_adaptive_config(CATALOG, CONFIG / 'adaptive_controllers.yaml', CONFIG)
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
    session.clock = lambda: observations.time
    transitions: list[Transition] = []
    transport = effort or FakeEffortTransport()

    def sleep(dt: float) -> None:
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
        clock=lambda: observations.time,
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
    assert [d.kind for d in trial.decisions] == ['potential_contact', 'settled']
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

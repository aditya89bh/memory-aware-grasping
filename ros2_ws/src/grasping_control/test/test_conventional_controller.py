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
"""The conventional baseline controller with a simulated gripper (no physics)."""

from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.classifier import ClassifierSettings
from grasping_control.application.conventional import ConventionalController, ConventionalTrial
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.profiles import load_profiles, ProfileSet
from grasping_control.application.records import ExecutionStatus, Operation, OutcomeLabel
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GripperSession
from grasping_control.application.testing import FakeObservations, SimulatedGripper
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
PROFILES = load_profiles(CATALOG, CONFIG / 'conventional_profiles.yaml', CONFIG)
GRIPPERS = ['franka_hand', 'robotiq_2f85']


@dataclass
class _Rig:
    gripper: SimulatedGripper
    session: GripperSession
    controller: ConventionalController

    def run(self, **context: object) -> ConventionalTrial:
        return self.controller.run(TaskContext.from_mapping({'trial_id': 'trial-1', **context}))


def _mappings(
    name: str, backend: str
) -> tuple[Callable[[float], float], Callable[[float], tuple[tuple[str, ...], tuple[float, ...]]]]:
    if name == 'franka_hand':
        joints = ('finger_joint1', 'finger_joint2')
        return (lambda finger: 2.0 * finger), (lambda a: (joints, (a / 2.0, a / 2.0)))
    adapter = create_adapter(CATALOG, name, backend, CONFIG)
    assert isinstance(adapter, RobotiqAdapter) and adapter.calibration is not None
    calibration = adapter.calibration
    return (
        lambda driver: calibration.opening(min(driver, calibration.closed_angle)),
        lambda a: (('left_driver_joint',), (calibration.driver_angle(a),)),
    )


def _rig(
    name: str,
    width: float | None = 0.05,
    backend: str = 'trajectory',
    profiles: ProfileSet = PROFILES,
    classifier: ClassifierSettings | None = None,
) -> _Rig:
    observations = FakeObservations(time=10.0)
    aperture_of, joint_state = _mappings(name, backend)
    gripper = SimulatedGripper(
        observations=observations,
        aperture_of=aperture_of,
        joint_state=joint_state,
        object_width_m=width,
        aperture_m=0.04,
    )
    gripper.publish()
    session = create_session(CATALOG, name, backend, gripper, observations, config_dir=CONFIG)
    session.clock = lambda: observations.time

    def sleep(dt: float) -> None:
        gripper.advance(dt)
        session.poll()

    controller = ConventionalController(
        session, profiles, classifier, sleep=sleep, clock=lambda: observations.time
    )
    return _Rig(gripper, session, controller)


@pytest.mark.parametrize('name', GRIPPERS)
def test_a_grasp_on_an_object_runs_the_sequence(name: str) -> None:
    rig = _rig(name)
    trial = rig.run(object_category='medium')
    record = trial.record
    assert record.command_ids == ('trial-1-open', 'trial-1-grasp')
    opened, grasped = record.results
    assert opened.status is ExecutionStatus.SUCCEEDED
    assert grasped.status is ExecutionStatus.ABORTED and grasped.stalled
    assert grasped.resolved is not None
    profile = PROFILES.profiles[name, 'trajectory', 'medium']
    assert grasped.resolved.native.speed == profile.speed.value
    assert grasped.resolved.native.effort == profile.effort.value
    assert rig.gripper.sent[0].command == opened.resolved.native  # type: ignore[union-attr]
    # Completion is not success: no backend observes retention.
    assert record.outcome is not None and record.outcome.label is OutcomeLabel.UNKNOWN
    assert record.profile_id == f'{name}/trajectory/medium' and record.profile_version == '0.1.0'
    assert record.provenance['profiles_sha256'] == PROFILES.sha256
    assert record.provenance['fallback'] == 'False'
    assert 'not a verified hold' in record.provenance['hold']
    assert record.task_context['object_category'] == 'medium'
    assert rig.session.engaged and len(rig.gripper.sent) == 2  # no release asked
    first, last = trial.snapshots[0].observation.stamp, trial.snapshots[-1].observation.stamp
    assert first is not None and last is not None
    assert last - first >= profile.observation_window_s - 1e-9
    assert record.errors == ()


def test_an_empty_closure_is_a_failure_only_where_measured() -> None:
    # The evidence window is measured on the application's receive times
    # (real time); here the gripper's time is simulated and passes at once,
    # so the window length rule is waived. The classifier tests cover it.
    instant = ClassifierSettings(min_window_s=1e-9)
    franka = _rig('franka_hand', width=None, classifier=instant).run().record
    assert franka.outcome is not None and franka.outcome.label is OutcomeLabel.FAILURE
    assert franka.provenance['fallback'] == 'True'  # no category declared
    robotiq = _rig('robotiq_2f85', width=None, classifier=instant).run().record
    assert robotiq.outcome is not None and robotiq.outcome.label is OutcomeLabel.UNKNOWN


@pytest.mark.parametrize('name', GRIPPERS)
def test_release_only_when_the_task_asks(name: str) -> None:
    rig = _rig(name)
    record = rig.run(object_category='small', release_after=True).record
    assert record.command_ids == ('trial-1-open', 'trial-1-grasp', 'trial-1-release')
    released = record.results[-1]
    assert released.request.operation is Operation.RELEASE
    assert released.status is ExecutionStatus.SUCCEEDED
    assert released.request.aperture_m == 0.06  # the small profile's opening
    assert not rig.session.engaged


def test_unsupported_configurations_are_not_run() -> None:
    rig = _rig('franka_hand', backend='parallel_gripper')
    record = rig.run(object_category='medium').record
    assert record.outcome is not None and record.outcome.label is OutcomeLabel.UNKNOWN
    assert record.outcome.reason.startswith('not run: no profile')
    assert rig.gripper.sent == [] and record.results == () and record.profile_id is None


def test_a_profile_is_validated_before_any_motion() -> None:
    key = ('franka_hand', 'trajectory', 'default')
    broken = replace(PROFILES.profiles[key], close_target_aperture_m=-0.01)
    profiles = replace(PROFILES, profiles={**PROFILES.profiles, key: broken})
    rig = _rig('franka_hand', profiles=profiles)
    record = rig.run().record
    assert record.outcome is not None
    assert record.outcome.reason.startswith('not run: invalid profile command: grasp')
    assert rig.gripper.sent == []


@pytest.mark.parametrize('name', GRIPPERS)
def test_trials_are_deterministic(name: str) -> None:
    runs = [_rig(name).run(object_category='large') for _ in range(3)]
    commands = [_rig_commands(run) for run in runs]
    assert commands[0] == commands[1] == commands[2]
    labels = {run.record.outcome.label for run in runs if run.record.outcome}
    assert len(labels) == 1


def _rig_commands(trial: ConventionalTrial) -> list[object]:
    return [result.resolved.native for result in trial.record.results if result.resolved]

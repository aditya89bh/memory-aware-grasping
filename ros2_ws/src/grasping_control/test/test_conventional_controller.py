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
import json
from pathlib import Path

from grasping_control.adapters.common import NativeCommand
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.classifier import ClassifierSettings
from grasping_control.application.conventional import ConventionalController, ConventionalTrial
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.profiles import load_profiles, ProfileSet, RetryBudget
from grasping_control.application.recording import (
    RECORD_SCHEMA,
    run_metadata,
    to_json_value,
    trial_record,
    TrialRecorder,
)
from grasping_control.application.records import ExecutionStatus, Operation, OutcomeLabel
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GatewayResponse, GripperSession
from grasping_control.application.state import SessionState
from grasping_control.application.testing import FakeObservations, SentGoal, SimulatedGripper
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
    ready_at: float | None = None  # the controller becomes ready at this time
    frozen: bool = False  # no more joint states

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
        if rig.ready_at is not None and observations.time >= rig.ready_at:
            gripper.issue = ''
        if not rig.frozen:
            gripper.advance(dt)
        else:
            observations.time += dt  # the joint state stops arriving
        session.poll()

    controller = ConventionalController(
        session, profiles, classifier, sleep=sleep, clock=lambda: observations.time
    )
    rig = _Rig(gripper, session, controller)
    return rig


@pytest.mark.parametrize('name', GRIPPERS)
def test_a_grasp_on_an_object_runs_the_sequence(name: str) -> None:
    rig = _rig(name)
    trial = rig.run(object_category='medium')
    record = trial.record
    assert record.command_ids == ('trial-1-open', 'trial-1-grasp')
    opened, grasped = record.results
    assert opened.status is ExecutionStatus.SUCCEEDED
    # A stall settles: the gateway's trajectory backend answers SUCCEEDED, stalled.
    assert grasped.status is ExecutionStatus.SUCCEEDED and grasped.stalled
    assert grasped.resolved is not None
    profile = PROFILES.profiles[name, 'trajectory', 'medium']
    assert grasped.resolved.native.speed == profile.speed.value
    assert grasped.resolved.native.effort == profile.effort.value
    assert rig.gripper.sent[0].command == opened.resolved.native  # type: ignore[union-attr]
    # Completion is not success: no backend observes retention.
    assert record.outcome is not None and record.outcome.label is OutcomeLabel.UNKNOWN
    assert (
        record.profile_id == f'{name}/trajectory/medium'
        and record.profile_version == PROFILES.version
    )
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


# Failure handling -----------------------------------------------------------


def _reject(goal: SentGoal) -> bool:
    goal.callbacks.rejected('rejected by the gateway')
    return True


def _timeout(goal: SentGoal) -> bool:
    goal.callbacks.accepted()
    goal.callbacks.finished(GatewayResponse(6, False, False, None, 'timeout', 'deadline'))
    return True


def _lost(goal: SentGoal) -> bool:
    goal.callbacks.accepted()
    goal.callbacks.failed('the gateway connection was lost')
    return True


def _unrequested_cancel(goal: SentGoal) -> bool:
    goal.callbacks.accepted()
    goal.callbacks.finished(GatewayResponse(5, False, False, None, 'canceled'))
    return True


def _natives(rig: _Rig) -> list[NativeCommand]:
    return [goal.command for goal in rig.gripper.sent]


@pytest.mark.parametrize('name', GRIPPERS)
def test_a_rejection_is_retried_once_with_the_same_command(name: str) -> None:
    rig = _rig(name)
    rig.gripper.script = [_reject]
    record = rig.run(object_category='medium').record
    assert record.retries == 1
    assert record.command_ids == ('trial-1-open', 'trial-1-open-retry1', 'trial-1-grasp')
    assert [r.status for r in record.results] == [
        ExecutionStatus.REJECTED,
        ExecutionStatus.SUCCEEDED,
        ExecutionStatus.SUCCEEDED,  # the grasp stalled on the object
    ]
    first, again, _ = _natives(rig)
    assert first == again  # no change of parameters
    assert any('rejected by the gateway' in e for e in record.errors)


def test_the_transient_budget_is_respected() -> None:
    rig = _rig('franka_hand')
    rig.gripper.script = [_reject, _reject]
    record = rig.run(object_category='medium').record
    assert record.retries == 1 and len(rig.gripper.sent) == 2  # two opens, no grasp
    assert record.outcome is not None and 'stopped: open did not complete (rejected' in (
        record.outcome.reason
    )
    key = ('franka_hand', 'trajectory', 'medium')
    strict = replace(PROFILES.profiles[key], retries=RetryBudget(0, 0))
    rig = _rig(
        'franka_hand', profiles=replace(PROFILES, profiles={**PROFILES.profiles, key: strict})
    )
    rig.gripper.script = [_reject]
    record = rig.run(object_category='medium').record
    assert record.retries == 0 and len(rig.gripper.sent) == 1


def test_an_unavailable_controller_waits_for_readiness_before_the_retry() -> None:
    rig = _rig('franka_hand')
    rig.gripper.issue = 'controller inactive'
    rig.ready_at = rig.gripper.observations.time + 1.0
    record = rig.run(object_category='medium').record
    assert record.retries == 1 and record.results[0].status is ExecutionStatus.REJECTED
    assert record.command_ids[:2] == ('trial-1-open', 'trial-1-open-retry1')
    assert len(rig.gripper.sent) == 2  # the refused open was never sent
    never = _rig('franka_hand')
    never.gripper.issue = 'controller inactive'
    record = never.run(object_category='medium').record
    assert never.gripper.sent == [] and record.retries == 0
    assert 'no retry: controller inactive' in record.errors


@pytest.mark.parametrize('step', [0, 1])
def test_a_timeout_stops_the_trial_without_retry_or_release(step: int) -> None:
    rig = _rig('franka_hand')
    rig.gripper.script = [lambda g: False] * step + [_timeout]
    record = rig.run(object_category='medium', release_after=True).record
    assert len(rig.gripper.sent) == step + 1  # nothing after the timeout
    assert record.results[-1].status is ExecutionStatus.TIMEOUT and record.retries == 0
    assert record.outcome is not None and record.outcome.label is OutcomeLabel.UNKNOWN
    assert record.outcome.reason.startswith(f'stopped: {["open", "grasp"][step]} did not')


@pytest.mark.parametrize('answer', [_lost, _unrequested_cancel])
def test_an_unresolved_grasp_is_reported_not_released(answer: Callable[[SentGoal], bool]) -> None:
    rig = _rig('robotiq_2f85')
    rig.gripper.script = [lambda g: False, answer]
    record = rig.run(object_category='medium', release_after=True).record
    assert record.results[-1].status is ExecutionStatus.UNKNOWN
    assert len(rig.gripper.sent) == 2  # no release, no re-grasp
    assert rig.session.state.state is SessionState.RECOVERY_REQUIRED  # left to an operator
    assert record.outcome is not None
    assert 'recovery required (report_unresolved)' in record.outcome.reason
    assert 'the grip is kept' in record.outcome.reason
    assert any(e.startswith('recovery required') for e in record.errors)


def test_missing_observations_in_the_window_are_recorded() -> None:
    rig = _rig('franka_hand')

    def grasp_then_freeze(goal: SentGoal) -> bool:
        rig.gripper.move(goal)
        rig.frozen = True
        return True

    rig.gripper.script = [lambda g: False, grasp_then_freeze]
    record = rig.run(object_category='medium').record
    assert record.outcome is not None and record.outcome.label is OutcomeLabel.UNKNOWN
    assert any('aperture not current' in e for e in record.errors)


def test_a_held_grasp_blocks_the_next_trial_without_releasing() -> None:
    rig = _rig('franka_hand')
    rig.run(object_category='medium')
    second = rig.controller.run(TaskContext('trial-2', 'medium')).record
    assert len(rig.gripper.sent) == 2  # only the first trial's open and grasp
    assert second.outcome is not None
    assert 'a grasp may be holding an object' in second.outcome.reason
    assert rig.session.engaged


# Records ------------------------------------------------------------------------


def test_a_trial_is_recorded_as_one_json_line(tmp_path: Path) -> None:
    rig = _rig('robotiq_2f85')
    rig.gripper.script = [_reject]
    trial = rig.run(object_category='small', release_after=True)
    config = [CONFIG / 'capabilities.yaml', CONFIG / 'conventional_profiles.yaml']
    metadata = run_metadata(config, seed=7, repository=Path(__file__).resolve().parent)
    recorder = TrialRecorder(tmp_path / 'runs' / 'trials.jsonl', metadata)
    recorder.write(trial)
    recorder.write(_rig('franka_hand').run(object_category='large'))
    lines = (tmp_path / 'runs' / 'trials.jsonl').read_text().splitlines()
    assert len(lines) == 2
    record = json.loads(lines[0])
    assert record['schema'] == RECORD_SCHEMA and record['diagnostic_only'] is True
    assert record['trial_id'] == 'trial-1' and record['gripper_id'] == 'robotiq_2f85'
    assert record['profile_id'] == 'robotiq_2f85/trajectory/small'
    assert record['profile_version'] == PROFILES.version and record['retries'] == 1
    assert record['command_ids'] == [
        'trial-1-open',
        'trial-1-open-retry1',
        'trial-1-grasp',
        'trial-1-release',
    ]
    grasp = record['commands'][2]
    assert grasp['operation'] == 'grasp' and grasp['requested']['aperture_m'] == 0.0
    assert grasp['resolved']['speed'] == {
        'value': 1.5,
        'unit': 'rad/s',
        'quantity': 'driver_reference_speed',
    }
    assert grasp['resolved']['effort']['value'] == 2.5
    assert grasp['native']['joint'] == 'left_driver_joint'
    assert grasp['result']['status'] == 'succeeded' and grasp['result']['stalled'] is True
    assert record['commands'][0]['result']['status'] == 'rejected'
    assert record['task_context'] == {
        'trial_id': 'trial-1',
        'object_category': 'small',
        'release_after': 'True',
        'notes': '',
    }
    assert record['selection']['fallback'] is False
    assert len(record['observations']) >= 20  # 1 s window, 0.05 s period
    assert {o['status'] for o in record['observations']} == {'estimated'}
    assert record['outcome']['label'] == 'unknown' and record['duration_s'] >= 0.0
    assert [e['evidence_type'] for e in record['evidence']] == [
        'command_execution',
        'aperture_series',
        'task_context',
    ]
    assert record['provenance']['profiles_sha256'] == PROFILES.sha256
    run = record['run']
    assert run['seed'] == 7 and len(run['config_sha256']) == 2
    assert run['git_commit'] != ''


def _walk(value: object) -> list[dict[str, object]]:
    if isinstance(value, dict):
        return [value, *(d for v in value.values() for d in _walk(v))]
    if isinstance(value, list):
        return [d for v in value for d in _walk(v)]
    return []


def test_records_carry_no_evaluator_data() -> None:
    record = trial_record(_rig('franka_hand').run(object_category='medium'))
    dicts = _walk(record)
    forbidden = {'evaluator', 'evaluator_label', 'ground_truth', 'displacement_m', 'retained'}
    assert not forbidden & {key for d in dicts for key in d}
    # Quantities only an evaluator has are listed as unavailable, never with a value.
    readings = [d for d in dicts if {'status', 'unit', 'value', 'reason'} <= set(d)]
    assert readings
    for reading in readings:
        if reading['status'] == 'unavailable':
            assert reading['value'] is None
    poses = [d['object_pose'] for d in dicts if 'object_pose' in d]
    assert poses
    for pose in poses:
        assert isinstance(pose, dict)
        assert (pose['status'], pose['value']) == ('unavailable', None)


def test_unrecordable_values_are_refused() -> None:
    assert to_json_value(float('nan')) == 'nan'
    with pytest.raises(TypeError):
        to_json_value(object())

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
"""Effort adjustment arbitration and lifecycle, gateway and application side (04B C08)."""

from collections.abc import Callable
from pathlib import Path

from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.adjustment import (
    AdjustmentBounds,
    Code,
    EffortAdjustmentRequest,
    EffortArbiter,
    Phase,
)
from grasping_control.application.effort import AdjustmentRecord, EffortAdjuster
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.protocol import (
    BusyError,
    InvalidCommandError,
    NotReadyError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import NativeParameter
from grasping_control.application.session import GripperSession
from grasping_control.application.state import SessionEvent
from grasping_control.application.testing import (
    FakeEffortTransport,
    FakeObservations,
    SentGoal,
    SimulatedGripper,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
BOUNDS = AdjustmentBounds(2.0, 100.0, 'N', 100.0, 0.0)
EFFORT = {
    'franka_hand': NativeParameter(40.0, 'N', 'actuator_tendon_force_limit'),
    'robotiq_2f85': NativeParameter(4.0, 'N*m', 'driver_torque_limit'),
}
GRIPPERS = pytest.mark.parametrize('name', ['franka_hand', 'robotiq_2f85'])


def _request(goal: str, effort: float = 30.0, adjustment: str = 'adj') -> EffortAdjustmentRequest:
    return EffortAdjustmentRequest(
        adjustment, goal, 'cmd', 'finger_joint1', 'N', effort, 20.0, 1.0
    )


def _arbiter(goal: str = 'g1') -> EffortArbiter:
    arbiter = EffortArbiter('finger_joint1', BOUNDS)
    arbiter.goal_started(goal)
    arbiter.goal_effort(goal, 20.0)
    return arbiter


# -- gateway side --------------------------------------------------------------


def test_a_succeeded_goal_is_retained_until_another_goal_starts() -> None:
    arbiter = _arbiter()
    arbiter.goal_ended('g1', 'succeeded')
    decision = arbiter.check(_request('g1'))
    assert decision.allowed and decision.phase is Phase.RETAINED
    arbiter.begin('adj')
    arbiter.applied(decision, 30.0)
    assert arbiter.effort == 30.0
    arbiter.goal_started('g2')  # a release or any other goal
    refused = arbiter.check(_request('g1'))
    assert refused.code is Code.NO_GRASP and 'g2 executes now' in refused.message


def test_retention_is_only_where_explicitly_supported() -> None:
    arbiter = EffortArbiter('finger_joint1', BOUNDS, retain=False)
    arbiter.goal_started('g1')
    arbiter.goal_effort('g1', 20.0)
    arbiter.goal_ended('g1', 'succeeded')
    assert arbiter.check(_request('g1')).code is Code.NO_GRASP


@pytest.mark.parametrize(
    ('outcome', 'code'),
    [
        ('timeout', Code.RECOVERY_REQUIRED),
        ('execution_failed', Code.RECOVERY_REQUIRED),
        ('canceled', Code.NO_GRASP),
        ('preempted', Code.NO_GRASP),
    ],
)
def test_goals_that_did_not_succeed_are_not_retained(outcome: str, code: Code) -> None:
    arbiter = _arbiter()
    arbiter.goal_ended('g1', outcome)
    decision = arbiter.check(_request('g1'))
    assert decision.code is code and outcome in decision.message
    assert arbiter.effort is None


def test_a_pending_cancellation_blocks_adjustment() -> None:
    arbiter = _arbiter()
    arbiter.cancel_requested('g1')
    assert arbiter.check(_request('g1')).code is Code.CANCELLATION_PENDING
    arbiter.goal_ended('g1', 'canceled')
    assert arbiter.check(_request('g1')).code is Code.NO_GRASP


def test_one_adjustment_at_a_time_and_none_while_a_goal_sets_its_limit() -> None:
    arbiter = _arbiter()
    first = arbiter.check(_request('g1'))
    arbiter.begin('adj-1')
    assert arbiter.check(_request('g1', adjustment='adj-2')).code is Code.CONFLICT
    arbiter.applied(first, 30.0)
    assert arbiter.check(_request('g1', adjustment='adj-2')).allowed
    arbiter.goal_started('g2')  # the new goal has not set its own limit yet
    assert arbiter.check(_request('g2')).code is Code.CONFLICT


def test_an_adjustment_answered_after_its_goal_was_replaced_changes_nothing() -> None:
    arbiter = _arbiter()
    decision = arbiter.check(_request('g1'))
    arbiter.begin('adj')
    arbiter.goal_started('g2')
    arbiter.goal_effort('g2', 5.0)
    arbiter.applied(decision, 30.0)
    assert arbiter.effort == 5.0 and arbiter.busy is None


def test_a_failed_retained_adjustment_leaves_the_limit_unknown() -> None:
    arbiter = _arbiter()
    arbiter.goal_ended('g1', 'succeeded')
    decision = arbiter.check(_request('g1'))
    arbiter.begin('adj')
    arbiter.failed(decision)
    refused = arbiter.check(_request('g1', adjustment='adj-2'))
    assert refused.code is Code.CONFLICT and 'not known' in refused.message


def test_another_goal_is_not_the_owner() -> None:
    assert _arbiter().check(_request('g9')).code is Code.NOT_OWNER


# -- application side ----------------------------------------------------------


Mapping = tuple[
    Callable[[float], float], Callable[[float], tuple[tuple[str, ...], tuple[float, ...]]]
]


def _mappings(name: str) -> Mapping:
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


def _session(
    name: str, script: list[Callable[[SentGoal], bool]] | None = None
) -> tuple[GripperSession, SimulatedGripper, FakeObservations]:
    observations = FakeObservations(time=10.0)
    aperture_of, joint_state = _mappings(name)
    gripper = SimulatedGripper(
        observations=observations,
        aperture_of=aperture_of,
        joint_state=joint_state,
        object_width_m=0.05,
        aperture_m=0.07 if name == 'franka_hand' else 0.08,
        script=script or [],
    )
    gripper.publish()
    session = create_session(CATALOG, name, 'trajectory', gripper, observations, config_dir=CONFIG)
    session.clock = lambda: observations.time
    return session, gripper, observations


def _accept_only(goal: SentGoal) -> bool:
    goal.callbacks.accepted()
    return True  # left executing


def _grasp(session: GripperSession, name: str) -> str:
    grasp_effort = 20.0 if name == 'franka_hand' else 2.5
    effort = NativeParameter(grasp_effort, EFFORT[name].unit, EFFORT[name].quantity)
    return session.grasp(0.01, effort=effort).command_id


@GRIPPERS
def test_the_executing_grasp_can_be_adjusted(name: str) -> None:
    session, gripper, _ = _session(name, [_accept_only])
    command_id = _grasp(session, name)
    transport = FakeEffortTransport()
    adjuster = EffortAdjuster(session, transport)
    answers: list[AdjustmentRecord] = []
    record = adjuster.request(command_id, EFFORT[name], 1.0, answers.append)
    sent = transport.requests[0]
    assert record.phase is Phase.ACTIVE
    assert sent.owner_goal_id == gripper.sent[0].ticket.goal_id
    assert (sent.unit, sent.requested_effort) == (EFFORT[name].unit, EFFORT[name].value)
    assert sent.expected_effort == (20.0 if name == 'franka_hand' else 2.5)
    assert answers and answers[0].result is not None and answers[0].result.applied
    assert adjuster.current_effort(command_id) == EFFORT[name].value
    assert adjuster.records[0].to_dict()['code'] == 'applied'


@GRIPPERS
def test_the_last_succeeded_grasp_is_retained_until_another_command(name: str) -> None:
    session, _, _ = _session(name)
    command_id = _grasp(session, name)  # stalls on the object: succeeded
    adjuster = EffortAdjuster(session, FakeEffortTransport())
    assert adjuster.request(command_id, EFFORT[name], 1.0).phase is Phase.RETAINED
    session.release()
    with pytest.raises(InvalidCommandError, match='neither'):
        adjuster.request(command_id, EFFORT[name], 1.0)


def test_a_release_in_progress_is_a_conflicting_command() -> None:
    session, _, _ = _session('franka_hand')
    command_id = _grasp(session, 'franka_hand')
    transport = session.transport
    assert isinstance(transport, SimulatedGripper)
    transport.script.append(_accept_only)
    session.release()
    with pytest.raises(BusyError, match='release'):
        EffortAdjuster(session, FakeEffortTransport()).request(
            command_id, EFFORT['franka_hand'], 1.0
        )


def test_an_unresolved_cancellation_blocks_adjustment() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    handle = session.grasp(0.01)
    handle.cancel()
    with pytest.raises(BusyError, match='cancellation'):
        EffortAdjuster(session, FakeEffortTransport()).request(
            handle.command_id, EFFORT['franka_hand'], 1.0
        )


def test_recovery_blocks_adjustment() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    session.state.fire(SessionEvent.UNRESOLVED, 'test: no terminal response')
    with pytest.raises(RecoveryRequiredError):
        EffortAdjuster(session, FakeEffortTransport()).request(
            command_id, EFFORT['franka_hand'], 1.0
        )


def test_a_goal_not_yet_accepted_cannot_be_adjusted() -> None:
    session, _, _ = _session('franka_hand', [lambda goal: True])  # no answer at all
    command_id = _grasp(session, 'franka_hand')
    with pytest.raises(NotReadyError, match='not accepted'):
        EffortAdjuster(session, FakeEffortTransport()).request(
            command_id, EFFORT['franka_hand'], 1.0
        )


def test_only_the_native_effort_quantity_is_accepted() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    adjuster = EffortAdjuster(session, FakeEffortTransport())
    with pytest.raises(InvalidCommandError, match='actuator_tendon_force_limit in N'):
        adjuster.request(command_id, EFFORT['robotiq_2f85'], 1.0)
    with pytest.raises(InvalidCommandError, match='deadline_s'):
        adjuster.request(command_id, EFFORT['franka_hand'], 0.0)


def test_one_adjustment_in_flight() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    transport = FakeEffortTransport(auto=False)
    adjuster = EffortAdjuster(session, transport)
    adjuster.request(command_id, EFFORT['franka_hand'], 1.0)
    with pytest.raises(BusyError, match='waiting for its answer'):
        adjuster.request(command_id, EFFORT['franka_hand'], 1.0)
    transport.answer(Code.CONFLICT, 'gateway busy')
    record = adjuster.records[0]
    assert record.result is not None and record.result.code is Code.CONFLICT
    assert adjuster.current_effort(command_id) == 20.0  # unchanged: not applied


def test_the_servo_backend_has_no_effort_input() -> None:
    observations = FakeObservations(time=10.0)
    gripper = SimulatedGripper(observations=observations)
    session = create_session(
        CATALOG, 'franka_hand', 'parallel_gripper', gripper, observations, config_dir=CONFIG
    )
    with pytest.raises(UnsupportedOperationError, match='no effort input'):
        EffortAdjuster(session, FakeEffortTransport()).request('x', EFFORT['franka_hand'], 1.0)

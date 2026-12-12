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
Effort adjustment arbitration and lifecycle (04B C08), and its limits (C09).

Gateway and application side.
"""

from collections.abc import Callable
from pathlib import Path
import uuid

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


def _request(
    goal: str, effort: float = 30.0, adjustment: str = '', expected: float = 20.0
) -> EffortAdjustmentRequest:
    # Adjustment ids are used once (C09): a fresh one unless given.
    return EffortAdjustmentRequest(
        adjustment or uuid.uuid4().hex, goal, 'cmd', 'finger_joint1', 'N', effort, expected, 1.0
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
    assert arbiter.check(_request('g1')).code is Code.CONFLICT
    arbiter.applied(first, 30.0)
    assert arbiter.check(_request('g1', expected=30.0)).allowed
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


# -- limits: step, rate, expectation, duplicates, deadlines (C09) ---------------

LIMITED = AdjustmentBounds(2.0, 100.0, 'N', 15.0, 0.1)


def _limited(goal: str = 'g1') -> EffortArbiter:
    arbiter = EffortArbiter('finger_joint1', LIMITED)
    arbiter.goal_started(goal)
    arbiter.goal_effort(goal, 20.0)
    return arbiter


def _limited_request(
    adjustment: str, effort: float, expected: float = 20.0, deadline: float = 1.0
) -> EffortAdjustmentRequest:
    return EffortAdjustmentRequest(
        adjustment, 'g1', 'cmd', 'finger_joint1', 'N', effort, expected, deadline
    )


def test_the_default_bounds_scale_with_the_range() -> None:
    franka = AdjustmentBounds.default(2.0, 100.0, 'N')
    robotiq = AdjustmentBounds.default(0.5, 5.0, 'N*m')
    assert franka.max_step == pytest.approx(58.8)
    assert robotiq.max_step == pytest.approx(2.7)
    assert franka.min_interval_s == robotiq.min_interval_s == 0.1
    assert AdjustmentBounds.default(2.0, 100.0, 'N', max_step=5.0).max_step == 5.0


def test_a_step_larger_than_the_limit_is_refused() -> None:
    arbiter = _limited()
    refused = arbiter.check(_limited_request('a', 40.0), now=1.0)
    assert refused.code is Code.STEP_TOO_LARGE and '15.0' in refused.message
    assert arbiter.check(_limited_request('b', 35.0), now=1.0).allowed  # exactly one step
    assert arbiter.check(_limited_request('c', 5.0), now=1.0).allowed  # lowering too


def test_adjustments_are_rate_limited() -> None:
    arbiter = _limited()
    first = arbiter.check(_limited_request('a', 30.0), now=1.0)
    arbiter.begin('a')
    arbiter.applied(first, 30.0, now=1.0)
    early = arbiter.check(_limited_request('b', 35.0, expected=30.0), now=1.05)
    assert early.code is Code.TOO_SOON
    assert arbiter.check(_limited_request('c', 35.0, expected=30.0), now=1.1).allowed


def test_the_client_must_know_the_applied_limit() -> None:
    arbiter = _limited()
    stale = arbiter.check(_limited_request('a', 30.0, expected=25.0), now=1.0)
    assert stale.code is Code.STALE_EXPECTATION and stale.previous_effort == 20.0
    assert 'not 25.0' in stale.message


def test_an_adjustment_id_is_used_once() -> None:
    arbiter = _limited()
    assert arbiter.check(_limited_request('a', 30.0, expected=25.0), now=1.0).code is (
        Code.STALE_EXPECTATION
    )
    # Even a refused request's id cannot be reused: the client must send a new one.
    assert arbiter.check(_limited_request('a', 30.0), now=1.0).code is Code.DUPLICATE


def test_a_deadline_the_gateway_cannot_meet_is_refused() -> None:
    arbiter = _limited()
    short = arbiter.check(_limited_request('a', 30.0, deadline=0.01), now=1.0)
    assert short.code is Code.DEADLINE_TOO_SHORT


def test_limits_do_not_apply_before_ownership_is_settled() -> None:
    arbiter = _limited()
    other = EffortAdjustmentRequest('a', 'g2', 'cmd', 'finger_joint1', 'N', 90.0, 1.0, 0.0)
    assert arbiter.check(other, now=1.0).code is Code.INVALID_REQUEST  # deadline 0 is invalid


def test_an_unanswered_adjustment_leaves_the_limit_unknown() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    transport = FakeEffortTransport(auto=False)
    adjuster = EffortAdjuster(session, transport)
    answers: list[AdjustmentRecord] = []
    record = adjuster.request(command_id, EFFORT['franka_hand'], 0.2, answers.append)
    assert adjuster.poll(record.sent.monotonic + 0.1) is None  # within the deadline
    expired = adjuster.poll(record.sent.monotonic + 0.21)
    assert expired is not None and expired.result is not None
    assert expired.result.code is Code.DEADLINE_EXPIRED and not expired.result.applied
    assert answers == [expired]
    assert adjuster.current_effort(command_id) is None
    with pytest.raises(NotReadyError, match='not known'):
        adjuster.request(command_id, EFFORT['franka_hand'], 0.2)
    # The late answer: the limit was set after all, and is known again.
    transport.answer(Code.APPLIED)
    assert answers == [expired]  # the callback had its one answer
    assert len(adjuster.late) == 1
    assert adjuster.current_effort(command_id) == 40.0
    assert adjuster.request(command_id, EFFORT['franka_hand'], 0.2).request.expected_effort == 40.0


def test_a_late_refusal_keeps_the_limit_unknown() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    transport = FakeEffortTransport(auto=False)
    adjuster = EffortAdjuster(session, transport)
    record = adjuster.request(command_id, EFFORT['franka_hand'], 0.2)
    adjuster.poll(record.sent.monotonic + 1.0)
    transport.answer(Code.NOT_APPLIED, 'parameter service did not answer')
    assert adjuster.current_effort(command_id) is None
    assert adjuster.records[0].result is not None
    assert adjuster.records[0].result.code is Code.DEADLINE_EXPIRED


def test_an_acknowledgment_states_no_force() -> None:
    session, _, _ = _session('franka_hand', [_accept_only])
    command_id = _grasp(session, 'franka_hand')
    adjuster = EffortAdjuster(session, FakeEffortTransport())
    record = adjuster.request(command_id, EFFORT['franka_hand'], 1.0)
    result = adjuster.records[0].result
    assert record.pending is False or result is not None
    assert result is not None and 'not measured' in result.message
    assert 'force' not in {key for key in adjuster.records[0].to_dict() if key.endswith('_n')}

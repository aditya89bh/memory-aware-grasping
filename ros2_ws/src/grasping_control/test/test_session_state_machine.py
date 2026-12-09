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
"""The session state machine: explicit states, allowed transitions, refusals."""

from pathlib import Path

from grasping_control.adapters.franka import FINGER_JOINTS
from grasping_control.application.grippers import create_session
from grasping_control.application.protocol import (
    BusyError,
    GripEngagedError,
    InvalidCommandError,
    NotReadyError,
    RecoveryRequiredError,
)
from grasping_control.application.records import ExecutionStatus, MotionDisposition
from grasping_control.application.session import GatewayResponse, GripperSession
from grasping_control.application.state import (
    SessionEvent,
    SessionState,
    SessionStateMachine,
    StateError,
    TRANSITIONS,
)
from grasping_control.application.testing import FakeObservations, FakeTransport
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
S, E = SessionState, SessionEvent


def _session() -> tuple[GripperSession, FakeTransport, FakeObservations]:
    transport, observations = FakeTransport(), FakeObservations(time=5.0)
    observations.set_positions(FINGER_JOINTS, (0.04, 0.04))
    session = create_session(CATALOG, 'franka_hand', 'parallel_gripper', transport, observations)
    return session, transport, observations


def _state(session: GripperSession) -> SessionState:
    # Read through a function: mypy would narrow the property across asserts.
    return session.state.state


def _engaged(session: GripperSession) -> bool:
    return session.engaged


def _settle(session: GripperSession, observations: FakeObservations, finger: float = 0.03) -> None:
    """Publish 0.3 s of unchanged joint states, polled by the session."""
    for _ in range(4):
        observations.time += 0.1
        observations.set_positions(FINGER_JOINTS, (finger, finger))
        session.poll()


def test_only_listed_transitions_are_allowed() -> None:
    for state in SessionState:
        for event in SessionEvent:
            machine = SessionStateMachine()
            machine._state = state
            if (state, event) in TRANSITIONS:
                assert machine.fire(event) is TRANSITIONS[state, event]
            else:
                with pytest.raises(StateError):
                    machine.fire(event)
                assert machine.state is state and machine.history == []


def test_a_command_starts_only_from_idle_or_holding() -> None:
    starts = {state for (state, event) in TRANSITIONS if event is E.SUBMIT}
    assert starts == {S.IDLE, S.HOLDING}
    assert TRANSITIONS[S.RECOVERY_REQUIRED, E.RECOVERED] is S.IDLE
    assert {event for (state, event) in TRANSITIONS if state is S.RECOVERY_REQUIRED} == {
        E.RECOVERED
    }


def test_the_history_records_each_transition() -> None:
    session, transport, observations = _session()
    session.open().cancel()
    transport.sent[0].callbacks.cancel_response(True)
    _settle(session, observations)
    transport.sent[0].callbacks.finished(GatewayResponse(5, False, False, 0.04, 'canceled'))
    path = [(t.source, t.event, t.target) for t in session.state.history]
    assert path == [
        (S.IDLE, E.SUBMIT, S.VALIDATING),
        (S.VALIDATING, E.DISPATCHED, S.EXECUTING),
        (S.EXECUTING, E.CANCEL_REQUESTED, S.CANCEL_PENDING),
        (S.CANCEL_PENDING, E.RESOLVED, S.IDLE),
    ]
    stamps = [t.stamp.monotonic for t in session.state.history]
    assert stamps == sorted(stamps)


def test_a_refusal_returns_to_idle_without_dispatch() -> None:
    session, transport, _ = _session()
    with pytest.raises(InvalidCommandError):
        session.move(0.5)
    transport.issue = 'controller inactive'
    with pytest.raises(NotReadyError):
        session.open()
    assert _state(session) is S.IDLE and transport.sent == []
    assert [t.event for t in session.state.history] == [E.SUBMIT, E.REFUSED] * 2


def test_a_second_command_is_refused_not_preempting() -> None:
    session, transport, _ = _session()
    first = session.move(0.06)
    assert _state(session) is S.EXECUTING
    with pytest.raises(BusyError, match='executing'):
        session.open()
    first.cancel()
    with pytest.raises(BusyError, match='cancel_pending'):
        session.open()
    assert len(transport.sent) == 1 and transport.sent[0].ticket.cancels == 1


def test_the_session_state_is_not_the_command_status() -> None:
    session, transport, observations = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()
    _settle(session, observations)
    transport.sent[0].callbacks.finished(GatewayResponse(6, False, True, 0.05, 'timeout'))
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.TIMEOUT
    assert _state(session) is S.IDLE  # resolved: terminal status, fingers stationary
    assert result.motion is MotionDisposition.STATIONARY


def test_an_unresolved_command_requires_explicit_recovery() -> None:
    session, transport, observations = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()  # it may be moving
    transport.sent[0].callbacks.failed('the action server vanished')
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.UNKNOWN
    assert _state(session) is S.RECOVERY_REQUIRED
    with pytest.raises(RecoveryRequiredError, match='vanished') as refused:
        session.open()
    assert refused.value.result is not None
    assert refused.value.result.status is ExecutionStatus.REJECTED
    observations.time = 9.0  # the joint state is now stale
    with pytest.raises(NotReadyError, match=r'not verified stationary \(unknown: no current'):
        session.recover('operator checked the gripper')
    for finger in (0.030, 0.031, 0.032, 0.033):  # fresh, but still moving
        observations.time += 0.1
        observations.set_positions(FINGER_JOINTS, (finger, finger))
        session.poll()
    with pytest.raises(NotReadyError, match='moving: aperture changed'):
        session.recover('operator checked the gripper')
    transport.issue = 'controller inactive'
    with pytest.raises(NotReadyError, match='controller inactive'):
        session.recover('operator checked the gripper')
    transport.issue = ''
    _settle(session, observations, 0.033)
    session.recover('operator checked the gripper')
    assert _state(session) is S.IDLE and len(transport.sent) == 1
    with pytest.raises(StateError):
        session.recover('again')
    session.open()
    assert len(transport.sent) == 2


def test_after_a_grasp_only_release_is_accepted() -> None:
    session, transport, _ = _session()
    session.grasp(0.0)
    transport.sent[0].callbacks.accepted()
    transport.sent[0].callbacks.finished(
        GatewayResponse(6, False, True, 0.03, 'execution_failed', 'stalled')
    )
    assert _state(session) is S.IDLE and _engaged(session)
    with pytest.raises(GripEngagedError, match='release it explicitly'):
        session.open()
    with pytest.raises(GripEngagedError):
        session.move(0.06)
    with pytest.raises(GripEngagedError):
        session.grasp(0.0)
    assert len(transport.sent) == 1
    session.release()
    transport.sent[1].succeed()
    assert not _engaged(session)
    session.move(0.06)
    assert len(transport.sent) == 3


def test_a_rejected_grasp_engages_nothing() -> None:
    session, transport, _ = _session()
    session.grasp(0.0)
    transport.sent[0].callbacks.rejected('goal rejected')
    assert not _engaged(session) and _state(session) is S.IDLE


def test_an_interrupted_command_needs_verified_stationary_fingers() -> None:
    session, transport, observations = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()
    handle.cancel()
    transport.sent[0].callbacks.cancel_response(True)
    observations.time += 0.1  # one fresh reading: too short to verify
    observations.set_positions(FINGER_JOINTS, (0.035, 0.035))
    transport.sent[0].callbacks.finished(GatewayResponse(5, False, False, 0.035, 'canceled'))
    assert handle.result() is None and _state(session) is S.CANCEL_PENDING  # settling
    with pytest.raises(BusyError):
        session.open()
    clock = [1000.0]
    session.clock = lambda: clock[0]
    handle.settle_deadline = 1000.5  # type: ignore[attr-defined]
    clock[0] = 1001.0  # past the settle bound, with no more readings
    session.poll()
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.CANCELED
    assert result.cancel_acknowledged is True and result.motion is MotionDisposition.UNKNOWN
    assert _state(session) is S.RECOVERY_REQUIRED
    assert 'canceled without fingers verified stationary' in session.state.recovery_reason
    assert len(transport.sent) == 1  # nothing was released or re-sent


def test_an_interrupted_command_resolves_once_the_fingers_settle() -> None:
    session, transport, observations = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()
    for finger in (0.030, 0.031, 0.032):  # moving
        observations.time += 0.1
        observations.set_positions(FINGER_JOINTS, (finger, finger))
        session.poll()
    handle.cancel()
    transport.sent[0].callbacks.cancel_response(True)
    transport.sent[0].callbacks.finished(GatewayResponse(5, False, False, 0.032, 'canceled'))
    assert handle.result() is None
    _settle(session, observations, 0.032)
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.CANCELED
    assert result.motion is MotionDisposition.STATIONARY
    assert _state(session) is S.IDLE


def test_commands_need_a_current_aperture_observation() -> None:
    session, transport, observations = _session()
    observations.time += 5.0  # the joint state is now stale
    with pytest.raises(NotReadyError, match=r'no current aperture observation \(stale') as stale:
        session.open()
    assert stale.value.result is not None and stale.value.result.errors[0].startswith('NOT_READY')
    observations.sample = None
    with pytest.raises(NotReadyError, match=r'no current aperture observation \(missing'):
        session.grasp(0.0)
    assert transport.sent == [] and _state(session) is S.IDLE
    observations.set_positions(FINGER_JOINTS, (0.03, 0.03))
    session.open()
    assert len(transport.sent) == 1

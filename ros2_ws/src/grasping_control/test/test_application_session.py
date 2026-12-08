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
"""The gripper execution session with a fake transport (no ROS 2 graph)."""

from __future__ import annotations

from pathlib import Path

from grasping_control.adapters.common import JointSample, NativeCommand, ReadingStatus
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.application.protocol import (
    BusyError,
    GripperProtocol,
    InvalidCommandError,
    NotReadyError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    MotionDisposition,
    Operation,
    ResolvedCommand,
)
from grasping_control.application.session import (
    GatewayResponse,
    GoalCallbacks,
    GripperSession,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
JOINTS = ('finger_joint1', 'finger_joint2')


class _Ticket:
    def __init__(self) -> None:
        self.cancels = 0

    def cancel(self) -> None:
        self.cancels += 1


class _Transport:
    def __init__(self) -> None:
        self.issue = ''
        self.sent: list[tuple[NativeCommand, GoalCallbacks, _Ticket]] = []

    def readiness(self) -> str:
        return self.issue

    def dispatch(self, command: NativeCommand, callbacks: GoalCallbacks) -> _Ticket:
        ticket = _Ticket()
        self.sent.append((command, callbacks, ticket))
        return ticket


class _Observations:
    def __init__(self) -> None:
        self.sample: JointSample | None = JointSample(10.0, JOINTS, (0.02, 0.02))
        self.time = 10.1

    def latest(self) -> JointSample | None:
        return self.sample

    def now(self) -> float:
        return self.time


class _HalfAperture:
    """Stand-in resolver: aperture to one finger, nothing else."""

    def resolve(self, command: GraspCommand) -> ResolvedCommand:
        aperture = 0.08 if command.aperture_m is None else command.aperture_m
        if aperture > 0.08:
            raise InvalidCommandError('too wide')
        return ResolvedCommand(
            command, aperture, None, None, 5.0, NativeCommand('finger_joint1', aperture / 2)
        )


def _active(session: GripperSession) -> object:
    # Read through a function: mypy would narrow the property across asserts.
    return session.active


@pytest.fixture
def parts() -> tuple[GripperSession, _Transport, _Observations]:
    transport, observations = _Transport(), _Observations()
    adapter = FrankaHandAdapter(CATALOG.get('franka_hand', 'parallel_gripper'))
    session = GripperSession(adapter, transport, observations, _HalfAperture(), 'test')
    return session, transport, observations


def test_the_session_is_a_gripper(parts: tuple[GripperSession, _Transport, _Observations]) -> None:
    session, _, observations = parts
    assert isinstance(session, GripperProtocol)
    assert session.get_capabilities().gripper_id == 'franka_hand'
    snapshot = session.get_observations()
    assert snapshot.backend_id == 'parallel_gripper' and snapshot.clock == 'ros'
    assert snapshot.observation['aperture'].value == pytest.approx(0.04)
    observations.time = 12.0  # 2 s later: stale, never current
    assert snapshot.observation['aperture'].current
    assert session.get_observations().observation['aperture'].status is ReadingStatus.STALE


def test_a_command_runs_to_its_result(
    parts: tuple[GripperSession, _Transport, _Observations],
) -> None:
    session, transport, _ = parts
    handle = session.open()
    assert not handle.done() and _active(session) is handle
    native, callbacks, _ = transport.sent[0]
    assert native == NativeCommand('finger_joint1', 0.04)
    seen: list[CommandResult] = []
    handle.add_done_callback(seen.append)
    callbacks.accepted()
    callbacks.finished(GatewayResponse(4, True, False, 0.04, 'succeeded'))
    result = handle.result()
    assert result is not None and seen == [result]
    assert result.status is ExecutionStatus.SUCCEEDED and result.accepted
    assert (result.reached_goal, result.stalled, result.gateway_outcome) == (
        True,
        False,
        'succeeded',
    )
    assert result.final_observation is not None
    assert _active(session) is None
    late: list[CommandResult] = []
    handle.add_done_callback(late.append)  # after the end: called at once
    assert late == [result]


def test_one_command_at_a_time(parts: tuple[GripperSession, _Transport, _Observations]) -> None:
    session, transport, _ = parts
    first = session.move(0.02)
    with pytest.raises(BusyError) as busy:
        session.move(0.05)
    assert busy.value.result is not None and busy.value.result.status is ExecutionStatus.REJECTED
    assert len(transport.sent) == 1  # nothing was dispatched, no preemption
    transport.sent[0][1].accepted()
    transport.sent[0][1].finished(GatewayResponse(6, False, True, None, 'execution_failed', 'x'))
    assert first.done() and _active(session) is None
    session.move(0.05)
    assert len(transport.sent) == 2


def test_refusals_dispatch_nothing(
    parts: tuple[GripperSession, _Transport, _Observations],
) -> None:
    session, transport, _ = parts
    for operation in (session.hold, session.stop):
        with pytest.raises(UnsupportedOperationError, match='not validated') as refused:
            operation()
        assert refused.value.result is not None
        assert refused.value.result.request.operation in (Operation.HOLD, Operation.STOP)
    with pytest.raises(InvalidCommandError):
        session.move(0.2)
    transport.issue = 'controller inactive'
    with pytest.raises(NotReadyError, match='controller inactive'):
        session.open()
    assert transport.sent == [] and session.active is None


def test_gateway_rejection_and_lost_responses(
    parts: tuple[GripperSession, _Transport, _Observations],
) -> None:
    session, transport, _ = parts
    handle = session.open()
    transport.sent[0][1].rejected('invalid command')
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.REJECTED
    assert not result.accepted and result.reason == 'invalid command'
    handle = session.open()
    transport.sent[1][1].accepted()
    transport.sent[1][1].failed('gateway disappeared')
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.UNKNOWN
    # A second terminal report is ignored.
    transport.sent[1][1].finished(GatewayResponse(4, True, False))
    assert handle.result() is result


def _settle(session: GripperSession, observations: _Observations) -> None:
    """Publish 0.3 s of unchanged joint states, polled by the session."""
    for _ in range(4):
        observations.time += 0.1
        observations.sample = JointSample(observations.time, JOINTS, (0.02, 0.02))
        session.poll()


def test_cancellation(parts: tuple[GripperSession, _Transport, _Observations]) -> None:
    session, transport, observations = parts
    handle = session.grasp(0.0)
    _, callbacks, ticket = transport.sent[0]
    callbacks.accepted()
    handle.cancel()
    handle.cancel()  # requested once
    assert ticket.cancels == 1
    callbacks.cancel_response(True)
    callbacks.finished(GatewayResponse(5, False, False, None, 'canceled', 'canceled'))
    assert handle.result() is None  # terminated; motion not yet verified
    _settle(session, observations)
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.CANCELED
    assert result.cancel_requested and result.cancel_acknowledged is True
    assert result.motion is MotionDisposition.STATIONARY


def test_lateness_is_judged_when_the_response_arrived() -> None:
    clock = [100.0]
    transport, observations = _Transport(), _Observations()
    adapter = FrankaHandAdapter(CATALOG.get('franka_hand', 'parallel_gripper'))
    session = GripperSession(
        adapter, transport, observations, _HalfAperture(), 'test', clock=lambda: clock[0]
    )
    handle = session.open()  # timeout 5 s from acceptance
    transport.sent[0][1].accepted()
    clock[0] = 106.0  # delivered after the deadline, received before it
    transport.sent[0][1].finished(GatewayResponse(4, True, False, received=104.9))
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.SUCCEEDED and not result.late
    handle = session.open()
    transport.sent[1][1].accepted()
    clock[0] = 111.5  # received after the deadline (106 + 5 s)
    transport.sent[1][1].finished(GatewayResponse(4, True, False))
    clock[0] += 1.1  # no fresh readings: settling ends unverified
    session.poll()
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.TIMEOUT and result.late

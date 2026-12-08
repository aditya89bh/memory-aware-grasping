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
"""Command deadlines with a fake monotonic clock (no ROS 2 graph)."""

from pathlib import Path

from grasping_control.adapters.franka import FINGER_JOINTS
from grasping_control.application.deadlines import CommandBudget, CommandDeadlines
from grasping_control.application.grippers import create_session
from grasping_control.application.records import ExecutionStatus
from grasping_control.application.resolution import ResolutionPolicy
from grasping_control.application.session import GatewayResponse, GripperSession
from grasping_control.application.state import SessionState
from grasping_control.application.testing import FakeObservations, FakeTransport
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
BUDGET = CommandBudget(acceptance_s=2.0, cancel_s=2.0, response_margin_s=2.0)


class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


def _session() -> tuple[GripperSession, FakeTransport, _Clock]:
    transport, observations, clock = FakeTransport(), FakeObservations(time=5.0), _Clock()
    observations.set_positions(FINGER_JOINTS, (0.04, 0.04))
    session = create_session(
        CATALOG,
        'franka_hand',
        'parallel_gripper',
        transport,
        observations,
        ResolutionPolicy(default_timeout_s=4.0),
        budget=BUDGET,
    )
    session.clock = clock
    return session, transport, clock


def test_budgets_must_be_positive_and_finite() -> None:
    for bad in (0.0, -1.0, float('inf'), float('nan')):
        with pytest.raises(ValueError, match='acceptance_s'):
            CommandBudget(acceptance_s=bad)


def test_deadlines_follow_the_phases() -> None:
    deadlines = CommandDeadlines(BUDGET, 4.0, dispatched=10.0)
    assert deadlines.acceptance == 12.0 and deadlines.response == 12.0 + 10.0 + 2.0
    assert not deadlines.acceptance_overdue(12.0) and deadlines.acceptance_overdue(12.1)
    deadlines.accept(11.0)
    assert not deadlines.late_acceptance
    assert (deadlines.execution, deadlines.response) == (15.0, 23.0)
    assert not deadlines.execution_expired(15.0) and deadlines.execution_expired(15.01)
    deadlines.request_cancel(16.0)
    deadlines.request_cancel(17.0)  # the first request sets the bound
    assert deadlines.cancel == 18.0 and deadlines.cancel_expired(18.5)
    late = CommandDeadlines(BUDGET, 4.0, dispatched=10.0)
    late.accept(12.5)
    assert late.late_acceptance and late.execution_expired(12.5)


def test_poll_is_quiet_while_within_bounds() -> None:
    session, transport, clock = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()
    clock.now += 11.9  # within the gateway timeout plus margin (12 s)
    session.poll()
    assert not handle.done()
    transport.sent[0].callbacks.finished(GatewayResponse(6, False, False, 0.03, 'timeout'))
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.TIMEOUT and result.late
    session.poll()  # nothing active: no effect
    assert session.state.state is SessionState.IDLE


def test_an_overdue_acceptance_is_recorded_and_judged_late() -> None:
    session, transport, clock = _session()
    handle = session.move(0.06)
    clock.now += 2.5
    session.poll()
    session.poll()  # recorded once
    transport.sent[0].callbacks.accepted()
    transport.sent[0].callbacks.finished(GatewayResponse(4, True, False, 0.03, 'succeeded'))
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.TIMEOUT and result.late
    assert result.errors[0] == 'no acceptance within 2 s'
    assert result.errors[1].startswith('accepted late: 2.500 s after dispatch')


def test_no_terminal_response_ends_unknown() -> None:
    session, transport, clock = _session()
    handle = session.move(0.06)
    transport.sent[0].callbacks.accepted()
    clock.now += 12.01
    session.poll()
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.UNKNOWN and result.accepted
    assert result.reason == 'no terminal response within 12 s'
    assert session.state.state is SessionState.RECOVERY_REQUIRED
    transport.sent[0].callbacks.finished(GatewayResponse(4, True, False))  # too late: ignored
    assert handle.result() is result


def test_no_acceptance_response_ends_unknown_not_rejected() -> None:
    session, _, clock = _session()
    handle = session.move(0.06)
    clock.now += 14.01
    session.poll()
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.UNKNOWN
    assert not result.accepted and 'no acceptance or rejection' in result.reason
    assert session.state.state is SessionState.RECOVERY_REQUIRED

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
"""Execution status classification: a truth table over the gateway's evidence."""

from grasping_control.application.execution_status import (
    classify_execution,
    ExecutionEvidence,
)
from grasping_control.application.records import ExecutionStatus
from grasping_control.execution import Outcome
import pytest

S = ExecutionStatus
ACCEPTED = {'accepted': True}


@pytest.mark.parametrize(
    'evidence, status, late, reason',
    [
        ({'accepted': False, 'rejected_reason': 'invalid command'}, S.REJECTED, False, 'invalid'),
        ({'accepted': False}, S.REJECTED, False, 'not accepted'),
        ({'accepted': False, 'acceptance_unanswered': True}, S.UNKNOWN, False, 'no acceptance'),
        (
            {'accepted': False, 'acceptance_unanswered': True, 'communication_failure': 'gone'},
            S.UNKNOWN,
            False,
            'gone',
        ),
        ({**ACCEPTED, 'communication_failure': 'server gone'}, S.UNKNOWN, False, 'server gone'),
        ({**ACCEPTED}, S.UNKNOWN, False, 'no terminal response'),
        ({**ACCEPTED, 'action_status': 4, 'gateway_outcome': 'succeeded'}, S.SUCCEEDED, False, ''),
        ({**ACCEPTED, 'action_status': 4}, S.SUCCEEDED, False, ''),
        (
            {**ACCEPTED, 'action_status': 4, 'deadline_expired': True},
            S.TIMEOUT,
            True,
            'only after the application deadline',
        ),
        (
            {**ACCEPTED, 'action_status': 5, 'cancel_requested': True},
            S.CANCELED,
            False,
            'on request',
        ),
        (
            {**ACCEPTED, 'action_status': 5, 'cancel_requested': True, 'deadline_expired': True},
            S.TIMEOUT,
            True,
            'at the application deadline',
        ),
        ({**ACCEPTED, 'action_status': 5}, S.UNKNOWN, False, 'without an application request'),
        (
            {**ACCEPTED, 'action_status': 6, 'gateway_outcome': 'timeout', 'detail': 'held'},
            S.TIMEOUT,
            False,
            'gateway execution deadline expired: held',
        ),
        (
            {**ACCEPTED, 'action_status': 6, 'gateway_outcome': 'preempted'},
            S.ABORTED,
            False,
            'preempted',
        ),
        (
            {**ACCEPTED, 'action_status': 6, 'gateway_outcome': 'execution_failed', 'detail': 'x'},
            S.ABORTED,
            False,
            'execution_failed: x',
        ),
        ({**ACCEPTED, 'action_status': 6}, S.ABORTED, False, 'outcome not received'),
        (
            {**ACCEPTED, 'action_status': 6, 'deadline_expired': True},
            S.TIMEOUT,
            True,
            'aborted after the application deadline',
        ),
        (
            {**ACCEPTED, 'action_status': 4, 'gateway_outcome': 'timeout'},
            S.UNKNOWN,
            False,
            'contradicts',
        ),
        (
            {**ACCEPTED, 'action_status': 6, 'gateway_outcome': 'exploded'},
            S.UNKNOWN,
            False,
            'unknown',
        ),
        ({**ACCEPTED, 'action_status': 2}, S.UNKNOWN, False, 'not a terminal status'),
    ],
)
def test_truth_table(evidence: dict[str, object], status: S, late: bool, reason: str) -> None:
    classified = classify_execution(ExecutionEvidence(**evidence))  # type: ignore[arg-type]
    assert classified.status is status
    assert classified.late is late
    assert reason in classified.reason


def test_every_gateway_outcome_is_classified() -> None:
    for outcome in Outcome:
        classified = classify_execution(
            ExecutionEvidence(
                True,
                action_status=outcome.status,
                gateway_outcome=outcome.value,
                cancel_requested=outcome is Outcome.CANCELED,
            )
        )
        assert classified.status is not ExecutionStatus.UNKNOWN, outcome


def test_success_is_never_late() -> None:
    late = classify_execution(ExecutionEvidence(True, action_status=4, deadline_expired=True))
    assert late.status is not ExecutionStatus.SUCCEEDED

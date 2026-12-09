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
Classify how a command ended (execution status), not what it achieved.

The evidence is the gateway's own: the action's terminal status code
(action_msgs/GoalStatus), the gateway's outcome name from
``/gripper/command_outcomes`` (grasping_control.execution.Outcome: which of
the ABORTED cases it was), the result's ``reached_goal`` and ``stalled``
flags, plus what the application itself saw (acceptance, rejection, its
own deadline, communication failure). All of it is kept in the result.

=====================================  ===================================
Evidence                               Execution status
=====================================  ===================================
goal rejected (validation, readiness)  REJECTED (nothing was commanded)
no acceptance response at all          UNKNOWN (it may have been accepted)
no terminal response                   UNKNOWN (communication loss)
status SUCCEEDED, on time              SUCCEEDED
status SUCCEEDED after the deadline    TIMEOUT (never an on-time success)
status CANCELED, cancel requested      CANCELED, or TIMEOUT if the
                                       application cancelled at its deadline
gateway outcome ``timeout``            TIMEOUT
gateway outcome ``preempted`` or       ABORTED
``execution_failed``, or ABORTED
without an outcome
status and outcome contradict          UNKNOWN
any other status code                  UNKNOWN
=====================================  ===================================

``reached_goal`` means within tolerance of the target, ``stalled`` that
motion stopped before it (contact, a jam or a mechanical stop). Neither,
nor SUCCEEDED, says anything about an object.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.application.records import ExecutionStatus
from grasping_control.execution import (
    Outcome,
    STATUS_ABORTED,
    STATUS_CANCELED,
    STATUS_SUCCEEDED,
)

# The action status each gateway outcome is reported with.
_OUTCOME_STATUS = {outcome.value: outcome.status for outcome in Outcome}


@dataclass(frozen=True)
class ExecutionEvidence:
    """What is known about how one command ended."""

    accepted: bool  # the gateway accepted the goal
    rejected_reason: str = ''  # the gateway or application refused it
    action_status: int | None = None  # terminal GoalStatus code; None: no response
    gateway_outcome: str | None = None  # from /gripper/command_outcomes, if received
    detail: str = ''  # the gateway's detail, if any
    deadline_expired: bool = False  # the application deadline passed before the response
    cancel_requested: bool = False
    communication_failure: str = ''  # why no reliable response exists
    acceptance_unanswered: bool = False  # neither acceptance nor rejection arrived


@dataclass(frozen=True)
class ExecutionClassification:
    """The execution status with its reason."""

    status: ExecutionStatus
    reason: str
    late: bool = False  # a terminal response arrived after the deadline


def classify_execution(evidence: ExecutionEvidence) -> ExecutionClassification:
    """Return the execution status for ``evidence`` (see the module table)."""
    if not evidence.accepted and evidence.acceptance_unanswered:
        return ExecutionClassification(
            ExecutionStatus.UNKNOWN,
            evidence.communication_failure or 'no acceptance or rejection was received',
        )
    if not evidence.accepted:
        return ExecutionClassification(
            ExecutionStatus.REJECTED, evidence.rejected_reason or 'the goal was not accepted'
        )
    if evidence.communication_failure:
        return ExecutionClassification(ExecutionStatus.UNKNOWN, evidence.communication_failure)
    status = evidence.action_status
    if status is None:
        return ExecutionClassification(ExecutionStatus.UNKNOWN, 'no terminal response')
    outcome = evidence.gateway_outcome
    if outcome is not None:
        expected = _OUTCOME_STATUS.get(outcome)
        if expected is None:
            return ExecutionClassification(
                ExecutionStatus.UNKNOWN, f'unknown gateway outcome {outcome!r}'
            )
        if expected != status:
            return ExecutionClassification(
                ExecutionStatus.UNKNOWN,
                f'action status {status} contradicts the gateway outcome {outcome!r}',
            )
    detail = f': {evidence.detail}' if evidence.detail else ''
    late = evidence.deadline_expired
    if status == STATUS_SUCCEEDED:
        if late:
            return ExecutionClassification(
                ExecutionStatus.TIMEOUT, 'succeeded only after the application deadline', True
            )
        return ExecutionClassification(ExecutionStatus.SUCCEEDED, '')
    if status == STATUS_CANCELED:
        if late:
            return ExecutionClassification(
                ExecutionStatus.TIMEOUT, 'cancelled at the application deadline' + detail, True
            )
        if not evidence.cancel_requested:
            return ExecutionClassification(
                ExecutionStatus.UNKNOWN, 'cancelled without an application request' + detail
            )
        return ExecutionClassification(ExecutionStatus.CANCELED, 'cancelled on request' + detail)
    if status == STATUS_ABORTED:
        if outcome == Outcome.TIMEOUT.value:
            return ExecutionClassification(
                ExecutionStatus.TIMEOUT, 'the gateway execution deadline expired' + detail, late
            )
        if late:
            return ExecutionClassification(
                ExecutionStatus.TIMEOUT, 'aborted after the application deadline' + detail, True
            )
        cause = outcome or 'aborted (gateway outcome not received)'
        return ExecutionClassification(ExecutionStatus.ABORTED, cause + detail)
    return ExecutionClassification(
        ExecutionStatus.UNKNOWN, f'action status {status} is not a terminal status'
    )

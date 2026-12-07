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
Outcomes of gripper command execution.

A command that passed validation and readiness checks ends in exactly one
outcome:

==================  ==========================================  =============
Outcome             Meaning                                     Action status
==================  ==========================================  =============
succeeded           the controller finished the goal             SUCCEEDED
canceled            cancelled at the client's request           CANCELED
preempted           replaced by a newer goal at the controller  ABORTED
timeout             the execution deadline expired; the         ABORTED
                    forwarded goal was cancelled
execution_failed    the controller was unavailable, rejected    ABORTED
                    or aborted the forwarded goal
==================  ==========================================  =============

A command that fails validation or readiness is *rejected* at the goal
request instead (no outcome; see /gripper/command_rejections). This module
has no ROS dependency.
"""

from __future__ import annotations

from enum import Enum
import math

# action_msgs/GoalStatus codes.
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6


class Outcome(Enum):
    """How an accepted command ended."""

    SUCCEEDED = 'succeeded'
    CANCELED = 'canceled'
    PREEMPTED = 'preempted'
    TIMEOUT = 'timeout'
    EXECUTION_FAILED = 'execution_failed'

    @property
    def status(self) -> int:
        """Return the action status the gateway reports for this outcome."""
        if self is Outcome.SUCCEEDED:
            return STATUS_SUCCEEDED
        if self is Outcome.CANCELED:
            return STATUS_CANCELED
        return STATUS_ABORTED


def classify(controller_status: int, cancel_requested: bool) -> Outcome:
    """Map the forwarded goal's terminal status to an outcome (no timeout)."""
    if controller_status == STATUS_SUCCEEDED:
        return Outcome.SUCCEEDED
    if controller_status == STATUS_CANCELED:
        # The controller cancels the active goal when a newer goal arrives.
        return Outcome.CANCELED if cancel_requested else Outcome.PREEMPTED
    return Outcome.EXECUTION_FAILED


def check_timeout(name: str, value: object) -> float:
    """Return ``value`` as a timeout in seconds; raise ValueError if not finite and > 0."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} must be a number of seconds, got {value!r}')
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0.0:
        raise ValueError(f'{name} must be finite and positive, got {seconds}')
    return seconds

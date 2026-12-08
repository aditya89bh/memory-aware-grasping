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

"""Unit tests of grasping_control.execution."""

import math

from grasping_control.execution import (
    check_timeout,
    classify,
    Outcome,
    STATUS_ABORTED,
    STATUS_CANCELED,
    STATUS_SUCCEEDED,
)
import pytest


@pytest.mark.parametrize(
    ('status', 'cancel_requested', 'outcome'),
    [
        (STATUS_SUCCEEDED, False, Outcome.SUCCEEDED),
        (STATUS_SUCCEEDED, True, Outcome.SUCCEEDED),  # finished before the cancel
        (STATUS_CANCELED, True, Outcome.CANCELED),
        (STATUS_CANCELED, False, Outcome.PREEMPTED),
        (STATUS_ABORTED, False, Outcome.EXECUTION_FAILED),
        (STATUS_ABORTED, True, Outcome.EXECUTION_FAILED),
        (0, False, Outcome.EXECUTION_FAILED),  # unknown
    ],
)
def test_classify(status: int, cancel_requested: bool, outcome: Outcome) -> None:
    assert classify(status, cancel_requested) is outcome


def test_action_status_of_each_outcome() -> None:
    assert Outcome.SUCCEEDED.status == STATUS_SUCCEEDED
    assert Outcome.CANCELED.status == STATUS_CANCELED
    for outcome in (Outcome.PREEMPTED, Outcome.TIMEOUT, Outcome.EXECUTION_FAILED):
        assert outcome.status == STATUS_ABORTED


@pytest.mark.parametrize('value', [0.001, 1, 10.0, 3600.0])
def test_valid_timeouts(value: float) -> None:
    assert check_timeout('t', value) == float(value)


@pytest.mark.parametrize('value', [0.0, -1.0, math.nan, math.inf, True, '5', None])
def test_invalid_timeouts(value: object) -> None:
    with pytest.raises(ValueError, match='t must'):
        check_timeout('t', value)

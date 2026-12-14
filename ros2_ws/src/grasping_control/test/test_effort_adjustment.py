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
"""The typed effort-adjustment request and answer (04B C06)."""

from dataclasses import replace
import math
import uuid

from grasping_control.adjustment import (
    AdjustmentBounds,
    Code,
    EFFORT_UNITS,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
    EffortArbiter,
    Phase,
)
from grasping_interfaces.srv import AdjustEffort
import pytest

REQUEST = EffortAdjustmentRequest(
    'adj-1', 'ab12', 'trial-grasp', 'finger_joint1', 'N', 30.0, 20.0, 0.5
)
BOUNDS = AdjustmentBounds(2.0, 100.0, 'N', 10.0, 0.1)


def _fresh() -> EffortAdjustmentRequest:
    """Return REQUEST with an adjustment id of its own (ids are used once)."""
    return replace(REQUEST, adjustment_id=uuid.uuid4().hex)


def test_the_units_are_the_native_effort_units() -> None:
    assert EFFORT_UNITS == {'franka_hand': 'N', 'robotiq_2f85': 'N*m'}


def test_a_well_formed_request_round_trips_through_the_service_message() -> None:
    assert REQUEST.problems() == []
    message = REQUEST.to_message(AdjustEffort.Request())
    assert EffortAdjustmentRequest.from_message(message) == REQUEST


@pytest.mark.parametrize(
    ('change', 'problem'),
    [
        ({'adjustment_id': ' '}, 'adjustment_id is empty'),
        ({'owner_goal_id': ''}, 'owner_goal_id is empty'),
        ({'unit': ''}, 'unit is empty'),
        ({'requested_effort': math.nan}, 'requested_effort is not finite'),
        ({'requested_effort': -1.0}, 'requested_effort must be positive'),
        ({'expected_effort': math.inf}, 'expected_effort is not finite'),
        ({'deadline_s': 0.0}, 'deadline_s must be positive'),
    ],
)
def test_malformed_requests_are_named(change: dict[str, object], problem: str) -> None:
    fields = {**REQUEST.__dict__, **change}
    assert problem in EffortAdjustmentRequest(**fields).problems()


def test_an_applied_answer_round_trips_and_claims_no_force() -> None:
    result = EffortAdjustmentResult(
        'adj-1',
        Code.APPLIED,
        'limit set',
        'ab12',
        Phase.RETAINED,
        20.0,
        30.0,
        BOUNDS,
        3.2,
        0.004,
        0.003,
    )
    response = result.to_message(AdjustEffort.Response())
    assert response.applied and response.code == 'applied'  # type: ignore[attr-defined]
    back = EffortAdjustmentResult.from_message('adj-1', response, 'N')
    assert back == result
    assert result.applied
    assert not hasattr(result, 'force') and not hasattr(result, 'retained')


def test_a_refusal_keeps_nan_for_missing_values() -> None:
    result = EffortAdjustmentResult('adj-2', Code.NO_GRASP, 'no goal to adjust')
    response = result.to_message(AdjustEffort.Response())
    assert not response.applied  # type: ignore[attr-defined]
    assert math.isnan(response.applied_effort)  # type: ignore[attr-defined]
    back = EffortAdjustmentResult.from_message('adj-2', response, 'N')
    assert back.code is Code.NO_GRASP and back.bounds is None and back.applied_effort is None


def test_an_unknown_code_is_read_as_not_applied() -> None:
    response = AdjustEffort.Response(applied=True, code='mystery', message='')
    back = EffortAdjustmentResult.from_message('adj-3', response, 'N')
    assert back.code is Code.NOT_APPLIED and not back.applied


def test_answers_must_be_explained() -> None:
    with pytest.raises(ValueError, match='needs a message'):
        EffortAdjustmentResult('adj', Code.CONFLICT, '')
    with pytest.raises(ValueError, match='goal, phase and effort'):
        EffortAdjustmentResult('adj', Code.APPLIED, 'set')


@pytest.mark.parametrize(
    'values',
    [
        (0.0, 100.0, 10.0, 0.1),
        (50.0, 20.0, 10.0, 0.1),
        (2.0, 100.0, 0.0, 0.1),
        (2.0, 100.0, 10.0, -0.1),
        (2.0, math.inf, 10.0, 0.1),
    ],
)
def test_unusable_bounds_are_rejected(values: tuple[float, float, float, float]) -> None:
    low, high, step, interval = values
    with pytest.raises(ValueError):
        AdjustmentBounds(low, high, 'N', step, interval)


def _arbiter() -> EffortArbiter:
    arbiter = EffortArbiter('finger_joint1', BOUNDS)
    arbiter.goal_started('ab12')
    arbiter.goal_effort('ab12', 20.0)
    return arbiter


def test_the_arbiter_allows_the_executing_goal_within_range() -> None:
    arbiter = _arbiter()
    decision = arbiter.check(_fresh())
    assert decision.allowed and decision.goal_id == 'ab12' and decision.phase is Phase.ACTIVE
    assert decision.previous_effort == 20.0
    arbiter.applied(decision, 30.0)
    assert arbiter.effort == 30.0


@pytest.mark.parametrize(
    ('change', 'code'),
    [
        ({'joint': 'finger_joint2'}, Code.INVALID_REQUEST),
        ({'unit': 'N*m'}, Code.INVALID_REQUEST),
        ({'requested_effort': math.nan}, Code.INVALID_REQUEST),
        ({'owner_goal_id': 'cd34'}, Code.NOT_OWNER),
        ({'requested_effort': 101.0}, Code.OUT_OF_RANGE),
        ({'requested_effort': 1.0}, Code.OUT_OF_RANGE),
    ],
)
def test_the_arbiter_refuses(change: dict[str, object], code: Code) -> None:
    request = EffortAdjustmentRequest(**{**REQUEST.__dict__, **change})
    decision = _arbiter().check(request)
    assert decision.code is code and decision.message


def test_no_goal_unsupported_and_unset_limits_are_refused() -> None:
    assert EffortArbiter('finger_joint1', None).check(_fresh()).code is Code.UNSUPPORTED
    idle = EffortArbiter('finger_joint1', BOUNDS)
    assert idle.check(_fresh()).code is Code.NO_GRASP
    idle.goal_started('ab12')  # its own limit is not set yet
    assert idle.check(_fresh()).code is Code.CONFLICT
    arbiter = _arbiter()
    arbiter.goal_ended('ab12')
    assert arbiter.check(_fresh()).code is Code.NO_GRASP


def test_a_failed_parameter_set_leaves_the_limit_unknown() -> None:
    arbiter = _arbiter()
    decision = arbiter.check(_fresh())
    arbiter.failed(decision)
    assert arbiter.effort is None
    assert arbiter.check(_fresh()).code is Code.CONFLICT

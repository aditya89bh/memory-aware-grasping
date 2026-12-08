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

"""Unit tests of grasping_control.validation."""

import array
import math

from grasping_control.validation import (
    CommandInterface,
    ErrorCode,
    GripperCommand,
    validate_command,
)
import pytest

POSITION_ONLY = CommandInterface('finger_joint1')
FULL = CommandInterface('finger_joint1', supports_speed=True, supports_effort=True)


def _codes(result: object) -> list[tuple[ErrorCode, str]]:
    return [(error.code, error.field) for error in result.errors]  # type: ignore[attr-defined]


def test_valid_position_is_returned_unchanged() -> None:
    result = validate_command(POSITION_ONLY, [0.0123])
    assert result.accepted
    assert result.command == GripperCommand(0.0123)
    assert result.errors == ()


def test_valid_full_command() -> None:
    result = validate_command(FULL, [0.02], [0.05], [10.0], ['finger_joint1'])
    assert result.command == GripperCommand(0.02, 0.05, 10.0)


def test_joint_state_arrays_are_accepted() -> None:
    # rclpy represents JointState.position as array.array('d').
    result = validate_command(FULL, array.array('d', [0.01]), array.array('d', [0.1]))
    assert result.command == GripperCommand(0.01, 0.1)


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize('field', ['position', 'velocity', 'effort'])
def test_non_finite_values_are_rejected(field: str, value: float) -> None:
    arguments = {'position': [0.01], 'velocity': [], 'effort': []}
    arguments[field] = [value]
    result = validate_command(FULL, **arguments)
    assert not result.accepted
    assert result.command is None
    assert _codes(result) == [(ErrorCode.NOT_FINITE, field)]


@pytest.mark.parametrize('value', ['0.01', None, True, 1j, [0.01]])
def test_non_numbers_are_rejected(value: object) -> None:
    result = validate_command(FULL, [value])
    assert _codes(result) == [(ErrorCode.NOT_A_NUMBER, 'position')]


def test_missing_position_is_rejected() -> None:
    assert _codes(validate_command(FULL, [])) == [(ErrorCode.MISSING, 'position')]


@pytest.mark.parametrize('field', ['position', 'velocity', 'effort'])
def test_wrong_dimension_is_rejected(field: str) -> None:
    arguments = {'position': [0.01], 'velocity': [], 'effort': []}
    arguments[field] = [0.01, 0.02]
    assert _codes(validate_command(FULL, **arguments)) == [(ErrorCode.WRONG_DIMENSION, field)]


@pytest.mark.parametrize('position', [0.01, '0.01', None, b'x'])
def test_non_sequences_are_malformed(position: object) -> None:
    assert _codes(validate_command(FULL, position)) == [(ErrorCode.MALFORMED, 'position')]


def test_unsupported_inputs_are_rejected_not_ignored() -> None:
    result = validate_command(POSITION_ONLY, [0.01], [0.05], [10.0])
    assert _codes(result) == [
        (ErrorCode.UNSUPPORTED, 'velocity'),
        (ErrorCode.UNSUPPORTED, 'effort'),
    ]


@pytest.mark.parametrize('names', [['finger_joint2'], ['finger_joint1', 'finger_joint2'], ['']])
def test_other_joint_names_are_rejected(names: list[str]) -> None:
    assert _codes(validate_command(FULL, [0.01], name=names)) == [
        (ErrorCode.UNKNOWN_JOINT, 'name')
    ]


def test_name_must_be_a_sequence() -> None:
    assert _codes(validate_command(FULL, [0.01], name='finger_joint1')) == [
        (ErrorCode.MALFORMED, 'name')
    ]


def test_all_errors_are_reported_together() -> None:
    result = validate_command(POSITION_ONLY, [math.nan], [1.0, 2.0], [5.0], ['x'])
    assert set(_codes(result)) == {
        (ErrorCode.UNKNOWN_JOINT, 'name'),
        (ErrorCode.NOT_FINITE, 'position'),
        (ErrorCode.WRONG_DIMENSION, 'velocity'),
        (ErrorCode.UNSUPPORTED, 'effort'),
    }
    assert all(str(error) for error in result.errors)

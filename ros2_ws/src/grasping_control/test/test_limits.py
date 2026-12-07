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

"""Unit tests of grasping_control.limits and the shipped limits configuration."""

import math
from pathlib import Path
from typing import Any

from grasping_control.limits import (
    Completion,
    ConfigurationError,
    GripperLimits,
    load_limits,
    parse_limits,
    Range,
    validate,
)
from grasping_control.validation import ErrorCode, GripperCommand
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'grippers.yaml'
LIMITS = GripperLimits(
    'test',
    'joint',
    position=Range(0.0, 0.04, 'm'),
    speed=Range(0.005, 0.1, 'm/s'),
    effort=Range(2.0, 100.0, 'N'),
)


@pytest.fixture(scope='module')
def shipped() -> dict[str, GripperLimits]:
    return load_limits(CONFIG)


def test_shipped_configuration(shipped: dict[str, GripperLimits]) -> None:
    assert set(shipped) == {'franka_hand', 'robotiq_2f85'}
    franka, robotiq = shipped['franka_hand'], shipped['robotiq_2f85']
    assert (franka.joint, franka.position) == ('finger_joint1', Range(0.0, 0.04, 'm'))
    assert (robotiq.joint, robotiq.position) == ('left_driver_joint', Range(0.0, 0.8, 'rad'))


def test_position_ranges_match_the_ros2_descriptions(shipped: dict[str, GripperLimits]) -> None:
    # The URDF command interface limits of the actuated joints.
    assert shipped['franka_hand'].position.high == 0.04
    assert shipped['robotiq_2f85'].position.high == 0.8


@pytest.mark.parametrize('position', [0.0, 0.04, 0.02, 1e-12, 0.04 - 1e-12])
def test_position_bounds_are_inclusive(position: float) -> None:
    assert validate(LIMITS, [position]).command == GripperCommand(position)


@pytest.mark.parametrize('position', [-1e-12, 0.04 + 1e-12, -0.01, 0.06, 1e9, -1e9])
def test_positions_outside_the_range_are_rejected(position: float) -> None:
    result = validate(LIMITS, [position])
    assert not result.accepted
    assert [(e.code, e.field) for e in result.errors] == [(ErrorCode.OUT_OF_RANGE, 'position')]


@pytest.mark.parametrize(
    ('field', 'value', 'accepted'),
    [
        ('velocity', 0.005, True),
        ('velocity', 0.1, True),
        ('velocity', 0.0, False),
        ('velocity', -0.05, False),
        ('velocity', 0.1000001, False),
        ('effort', 2.0, True),
        ('effort', 100.0, True),
        ('effort', 1.9999, False),
        ('effort', 0.0, False),
        ('effort', -10.0, False),
        ('effort', 100.5, False),
    ],
)
def test_speed_and_effort_bounds(field: str, value: float, accepted: bool) -> None:
    arguments: dict[str, Any] = {'position': [0.02], field: [value]}
    result = validate(LIMITS, **arguments)
    assert result.accepted is accepted
    if not accepted:
        assert [(e.code, e.field) for e in result.errors] == [(ErrorCode.OUT_OF_RANGE, field)]


def test_every_out_of_range_value_is_reported() -> None:
    result = validate(LIMITS, [0.5], [5.0], [500.0])
    assert [e.field for e in result.errors] == ['position', 'velocity', 'effort']
    assert all('outside' in e.message for e in result.errors)


def test_structural_errors_come_before_range_checks() -> None:
    result = validate(LIMITS, [math.nan], [5.0])
    assert [(e.code, e.field) for e in result.errors] == [(ErrorCode.NOT_FINITE, 'position')]


def test_unsupported_inputs_in_the_shipped_configuration(
    shipped: dict[str, GripperLimits],
) -> None:
    # Inputs the simulation cannot execute are rejected as unsupported
    # rather than accepted and ignored.
    for limits in shipped.values():
        result = validate(limits, [limits.position.low], [1e-3], [1.0])
        unsupported = {e.field for e in result.errors if e.code is ErrorCode.UNSUPPORTED}
        expected = {
            field
            for field, allowed in (('velocity', limits.speed), ('effort', limits.effort))
            if allowed is None
        }
        assert unsupported == expected


def test_supported_inputs_have_defaults_in_range(shipped: dict[str, GripperLimits]) -> None:
    for limits in shipped.values():
        for allowed in (limits.speed, limits.effort):
            if allowed is not None:
                assert allowed.default is not None
                assert allowed.contains(allowed.default)


def test_franka_speed_is_supported(shipped: dict[str, GripperLimits]) -> None:
    speed = shipped['franka_hand'].speed
    assert speed == Range(0.005, 0.1, 'm/s', 0.05)
    assert shipped['franka_hand'].completion == Completion(0.002, 0.001, 1.0)


def test_franka_effort_is_supported(shipped: dict[str, GripperLimits]) -> None:
    assert shipped['franka_hand'].effort == Range(2.0, 100.0, 'N', 20.0)


def test_robotiq_effort_is_supported(shipped: dict[str, GripperLimits]) -> None:
    assert shipped['robotiq_2f85'].effort == Range(0.5, 5.0, 'N*m', 5.0)


def test_robotiq_speed_is_supported(shipped: dict[str, GripperLimits]) -> None:
    speed = shipped['robotiq_2f85'].speed
    assert speed == Range(0.1, 1.5, 'rad/s', 1.0)
    assert shipped['robotiq_2f85'].completion == Completion(0.01, 0.05, 1.0)


def _config(**overrides: object) -> dict[str, Any]:
    entry: dict[str, Any] = {
        'joint': 'j',
        'position': {'unit': 'm', 'min': 0.0, 'max': 1.0},
        'speed': {'supported': True, 'unit': 'm/s', 'min': 0.1, 'max': 1.0, 'default': 0.5},
        'effort': {'supported': False, 'unit': 'N', 'min': 1.0, 'max': 2.0},
    }
    entry.update(overrides)
    return {'grippers': {'g': entry}}


def test_parse_valid_configuration() -> None:
    limits = parse_limits(_config())['g']
    assert limits.speed == Range(0.1, 1.0, 'm/s', 0.5)
    assert limits.completion is None
    assert limits.effort is None
    assert limits.interface.supports_speed and not limits.interface.supports_effort


@pytest.mark.parametrize(
    'overrides',
    [
        {'joint': None},
        {'position': {'unit': 'm', 'min': 1.0, 'max': 0.0}},
        {'position': {'unit': 'm', 'min': 0.0, 'max': float('inf')}},
        {'position': {'min': 0.0, 'max': 1.0}},
        {'position': None},
        {'speed': {'supported': 'yes', 'unit': 'm/s', 'min': 0.1, 'max': 1.0}},
        {'speed': {'supported': True, 'unit': 'm/s', 'min': 0.0, 'max': 1.0}},
        {'effort': {'supported': True, 'unit': 'N', 'min': 'x', 'max': 2.0}},
        {'speed': {'supported': True, 'unit': 'm/s', 'min': 0.1, 'max': 1.0}},
        {'speed': {'supported': True, 'unit': 'm/s', 'min': 0.1, 'max': 1.0, 'default': 2.0}},
        {'speed': {'supported': True, 'unit': 'm/s', 'min': 0.1, 'max': 1.0, 'default': None}},
        {'completion': 'x'},
        {'completion': {'goal_tolerance': 0.0, 'stall_velocity_threshold': 1, 'stall_timeout': 1}},
        {'completion': {'goal_tolerance': 0.1, 'stall_velocity_threshold': 1}},
    ],
)
def test_invalid_configuration_is_refused(overrides: dict[str, Any]) -> None:
    with pytest.raises(ConfigurationError):
        parse_limits(_config(**overrides))


@pytest.mark.parametrize('data', [None, [], {'grippers': []}, {'grippers': {'g': 'x'}}])
def test_malformed_configuration_is_refused(data: object) -> None:
    with pytest.raises(ConfigurationError):
        parse_limits(data)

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
Adapters reject commands the profile does not allow, before any is sent.

The checks are the gateway's own (grasping_control.limits.validate) with
the ranges of the discovered profile: unsupported inputs, values out of
range and non-finite values are rejected, nothing is clipped.
"""

import math
from pathlib import Path

from grasping_control.adapters.common import CommandRejectedError, NativeCommand
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_control.units import UnitError
from grasping_control.validation import ErrorCode
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


def _franka(catalog: CapabilityCatalog, backend: str) -> FrankaHandAdapter:
    return FrankaHandAdapter(catalog.get('franka_hand', backend))


def _robotiq(catalog: CapabilityCatalog, backend: str) -> RobotiqAdapter:
    return RobotiqAdapter.with_calibration(
        catalog.get('robotiq_2f85', backend), CONFIG / 'robotiq_2f85_aperture.yaml'
    )


def _codes(error: CommandRejectedError) -> dict[str, ErrorCode]:
    return {e.field: e.code for e in error.errors}


def test_the_adapter_limits_are_the_gateway_limits(catalog: CapabilityCatalog) -> None:
    limits = load_limits(CONFIG / 'grippers.yaml')
    for adapter in (_franka(catalog, 'trajectory'), _robotiq(catalog, 'trajectory')):
        gateway = limits[adapter.capabilities.gripper_id]
        assert adapter.limits.position == gateway.position
        assert adapter.limits.speed == gateway.speed
        assert adapter.limits.effort == gateway.effort
    servo = _franka(catalog, 'parallel_gripper').limits
    assert (servo.speed, servo.effort) == (None, None)


def test_commands_within_limits_pass(catalog: CapabilityCatalog) -> None:
    franka = _franka(catalog, 'trajectory')
    assert franka.command(0.08, 0.2, 100.0) == NativeCommand('finger_joint1', 0.04, 0.1, 100.0)
    assert franka.command(0.0, 0.01, 2.0).position == 0.0
    robotiq = _robotiq(catalog, 'trajectory')
    assert robotiq.native(0.8, 1.5, 0.5) == NativeCommand('left_driver_joint', 0.8, 1.5, 0.5)


@pytest.mark.parametrize(
    'aperture, aperture_speed, effort, field',
    [
        (0.0801, None, None, 'position'),  # 0.04005 m per finger
        (-0.001, None, None, 'position'),
        (0.05, 0.21, None, 'velocity'),  # 0.105 m/s per finger
        (0.05, 0.009, None, 'velocity'),
        (0.05, None, 100.5, 'effort'),
        (0.05, None, 1.0, 'effort'),
    ],
)
def test_franka_values_out_of_range_are_rejected(
    catalog: CapabilityCatalog,
    aperture: float,
    aperture_speed: float | None,
    effort: float | None,
    field: str,
) -> None:
    with pytest.raises(CommandRejectedError) as raised:
        _franka(catalog, 'trajectory').command(aperture, aperture_speed, effort)
    assert _codes(raised.value) == {field: ErrorCode.OUT_OF_RANGE}


@pytest.mark.parametrize(
    'position, speed, torque, field',
    [
        (0.81, None, None, 'position'),
        (0.4, 1.6, None, 'velocity'),
        (0.4, 0.05, None, 'velocity'),
        (0.4, None, 5.1, 'effort'),
        (0.4, None, 0.4, 'effort'),
    ],
)
def test_robotiq_values_out_of_range_are_rejected(
    catalog: CapabilityCatalog,
    position: float,
    speed: float | None,
    torque: float | None,
    field: str,
) -> None:
    with pytest.raises(CommandRejectedError) as raised:
        _robotiq(catalog, 'trajectory').native(position, speed, torque)
    assert _codes(raised.value) == {field: ErrorCode.OUT_OF_RANGE}


def test_the_servo_backend_rejects_speed_and_effort(catalog: CapabilityCatalog) -> None:
    franka = _franka(catalog, 'parallel_gripper')
    assert franka.command(0.05) == NativeCommand('finger_joint1', 0.025)
    with pytest.raises(CommandRejectedError) as raised:
        franka.command(0.05, aperture_speed=0.1, actuator_effort=20.0)
    assert _codes(raised.value) == {
        'velocity': ErrorCode.UNSUPPORTED,
        'effort': ErrorCode.UNSUPPORTED,
    }
    robotiq = _robotiq(catalog, 'parallel_gripper')
    with pytest.raises(CommandRejectedError) as raised:
        robotiq.command(0.05, driver_speed=1.0)
    assert _codes(raised.value) == {'velocity': ErrorCode.UNSUPPORTED}


def test_several_violations_are_all_reported(catalog: CapabilityCatalog) -> None:
    with pytest.raises(CommandRejectedError) as raised:
        _franka(catalog, 'trajectory').command(0.2, 1.0, 500.0)
    assert set(_codes(raised.value)) == {'position', 'velocity', 'effort'}
    assert 'outside' in str(raised.value)


@pytest.mark.parametrize('bad', [math.nan, math.inf])
def test_non_finite_values_are_rejected(catalog: CapabilityCatalog, bad: float) -> None:
    franka, robotiq = _franka(catalog, 'trajectory'), _robotiq(catalog, 'trajectory')
    with pytest.raises(UnitError, match='finite'):
        franka.command(bad)
    with pytest.raises(UnitError, match='finite'):
        franka.native(0.02, finger_speed=bad)
    with pytest.raises(UnitError, match='finite'):
        robotiq.native(0.4, actuator_torque=bad)
    with pytest.raises(UnitError, match='finite'):
        robotiq.command(bad)

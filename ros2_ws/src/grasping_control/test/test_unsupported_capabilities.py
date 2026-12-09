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
Unsupported and missing capabilities, across every adapter and backend.

Nothing unsupported is accepted, and nothing missing is replaced by a
value: no zero, no NaN, no value derived from another quantity.
"""

import copy
from dataclasses import replace
import math
from pathlib import Path
from typing import Any

from grasping_control.adapters.common import (
    CommandRejectedError,
    GripperAdapter,
    JointSample,
    ReadingStatus,
)
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import (
    CapabilityError,
    load_capabilities,
    Observation,
    parse_capabilities,
)
from grasping_control.limits import load_limits
from grasping_control.units import convert, UnitError
from grasping_control.validation import ErrorCode
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
LIMITS = load_limits(CONFIG / 'grippers.yaml')
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', LIMITS)
CALIBRATION = CONFIG / 'robotiq_2f85_aperture.yaml'
BACKENDS = ('trajectory', 'parallel_gripper')
NAN = math.nan


def _adapter(gripper: str, backend: str) -> GripperAdapter:
    if gripper == 'franka_hand':
        return FrankaHandAdapter(CATALOG.get(gripper, backend))
    return RobotiqAdapter.with_calibration(CATALOG.get(gripper, backend), CALIBRATION)


ADAPTERS = [(g, b) for g in ('franka_hand', 'robotiq_2f85') for b in BACKENDS]
# A plausible measured position per gripper, and its joints in /joint_states.
POSITION = {'franka_hand': 0.02, 'robotiq_2f85': 0.4}
JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': ('left_driver_joint',),
}


def _sample(gripper: str, stamp: float, fill: float) -> JointSample:
    joints = JOINTS[gripper]
    n = len(joints)
    return JointSample(stamp, joints, (POSITION[gripper],) * n, (fill,) * n, (fill,) * n)


@pytest.mark.parametrize('gripper, backend', ADAPTERS)
@pytest.mark.parametrize('fill', [NAN, 0.0, 1.0])
def test_unobservable_quantities_never_get_a_value(
    gripper: str, backend: str, fill: float
) -> None:
    # Velocity and effort fields filled with NaN, zero or a plausible number.
    adapter = _adapter(gripper, backend)
    observation = adapter.observe(_sample(gripper, 3.0, fill), now=3.0)
    hidden = adapter.capabilities.with_observation(
        Observation.UNAVAILABLE, Observation.EVALUATOR_ONLY
    )
    assert {'speed', 'effort', 'grasp_force', 'motor_current', 'object_detected'} <= set(hidden)
    for quantity in hidden:
        reading = observation[quantity]
        assert reading.status is ReadingStatus.UNAVAILABLE, quantity
        assert reading.value is None, quantity
        assert reading.reason, quantity


@pytest.mark.parametrize('gripper, backend', ADAPTERS)
def test_missing_and_stale_observations_are_not_values(gripper: str, backend: str) -> None:
    adapter = _adapter(gripper, backend)
    observable = adapter.capabilities.with_observation(
        Observation.OBSERVABLE, Observation.ESTIMATED
    )
    missing = adapter.observe(None, now=3.0)
    stale = adapter.observe(_sample(gripper, 1.0, NAN), now=3.0)
    fresh = adapter.observe(_sample(gripper, 3.0, NAN), now=3.0)
    for quantity in observable:
        assert missing[quantity].status is ReadingStatus.MISSING
        assert missing[quantity].value is None
        assert stale[quantity].status is ReadingStatus.STALE
        assert not stale[quantity].current
        # A stale reading keeps the last real value, flagged; it is not zero.
        assert stale[quantity].value == fresh[quantity].value
        assert fresh[quantity].current


@pytest.mark.parametrize('gripper, backend', ADAPTERS)
def test_unsupported_commands_are_reported(gripper: str, backend: str) -> None:
    profile = _adapter(gripper, backend).capabilities
    never = ['grasp_force', 'motor_current', 'object_detected', 'object_pose', 'torque']
    assert profile.unsupported_commands(never) == never
    if backend == 'parallel_gripper':
        assert profile.unsupported_commands(['speed', 'effort']) == ['speed', 'effort']
    assert profile.unsupported_commands(['position']) == []


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
def test_the_servo_backend_has_no_speed_or_effort(gripper: str) -> None:
    adapter = _adapter(gripper, 'parallel_gripper')
    with pytest.raises(CommandRejectedError) as raised:
        adapter.native(POSITION[gripper], 0.05, None)  # type: ignore[attr-defined]
    assert [e.code for e in raised.value.errors] == [ErrorCode.UNSUPPORTED]
    with pytest.raises(CommandRejectedError) as raised:
        adapter.native(POSITION[gripper], None, 2.0)  # type: ignore[attr-defined]
    assert [e.code for e in raised.value.errors] == [ErrorCode.UNSUPPORTED]


def test_a_gripper_without_speed_and_effort_limits() -> None:
    # A gripper whose limits support neither input: no profile may offer them.
    limits = dict(LIMITS, franka_hand=replace(LIMITS['franka_hand'], speed=None, effort=None))
    with (CONFIG / 'capabilities.yaml').open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    with pytest.raises(CapabilityError, match='does not support it'):
        parse_capabilities(data, limits)
    # Not even a backend without the input may declare it native.
    data = copy.deepcopy(data)
    data['profiles']['franka_hand']['backends'] = {
        'parallel_gripper': {
            'native': ['position'],
            'operations': ['open', 'move', 'grasp', 'release'],
        }
    }
    with pytest.raises(CapabilityError, match='does not support it'):
        parse_capabilities(data, limits)
    for quantity in ('speed', 'effort'):
        data['profiles']['franka_hand']['quantities'][quantity]['command'] = 'none'
    catalog = parse_capabilities(data, limits)
    adapter = FrankaHandAdapter(catalog.get('franka_hand', 'parallel_gripper'))
    assert sorted(adapter.capabilities.commandable()) == ['aperture', 'position']
    with pytest.raises(CommandRejectedError):
        adapter.command(0.05, aperture_speed=0.05)


def test_force_and_torque_are_never_interchanged() -> None:
    for from_unit, to_unit in (('N', 'N*m'), ('N*m', 'N'), ('N*m', 'A')):
        with pytest.raises(UnitError, match='no relationship'):
            convert(1.0, from_unit, to_unit)
    franka = CATALOG.get('franka_hand', 'trajectory')
    robotiq = CATALOG.get('robotiq_2f85', 'trajectory')
    assert (franka['effort'].unit, robotiq['effort'].unit) == ('N', 'N*m')
    assert franka['grasp_force'].unit == robotiq['grasp_force'].unit == 'N'
    assert not robotiq['grasp_force'].commandable


@pytest.mark.parametrize(
    'gripper, quantity, unit',
    [
        ('franka_hand', 'position', 'mm'),
        ('franka_hand', 'effort', 'N*m'),
        ('robotiq_2f85', 'effort', 'N'),
        ('robotiq_2f85', 'speed', 'deg/s'),
        ('robotiq_2f85', 'motor_current', 'mA'),
    ],
)
def test_invalid_units_are_rejected(gripper: str, quantity: str, unit: str) -> None:
    with (CONFIG / 'capabilities.yaml').open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    data['profiles'][gripper]['quantities'][quantity]['unit'] = unit
    with pytest.raises(CapabilityError, match='unit'):
        parse_capabilities(data, LIMITS)

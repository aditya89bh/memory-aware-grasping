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
"""Loading, validating and retrieving the capability profiles."""

from collections.abc import Callable
import copy
from dataclasses import replace
from pathlib import Path
from typing import Any

from grasping_control import gateway
from grasping_control.capabilities import (
    CapabilityError,
    Command,
    KNOWN_BACKENDS,
    load_capabilities,
    Observation,
    parse_capabilities,
    UnknownProfileError,
)
from grasping_control.limits import GripperLimits, load_limits
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='module')
def limits() -> dict[str, GripperLimits]:
    return load_limits(CONFIG / 'grippers.yaml')


@pytest.fixture(scope='module')
def raw() -> dict[str, Any]:
    with (CONFIG / 'capabilities.yaml').open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    return data


def test_every_gripper_and_backend_is_discovered(limits: dict[str, GripperLimits]) -> None:
    catalog = load_capabilities(CONFIG / 'capabilities.yaml', limits)
    assert catalog.grippers() == ['franka_hand', 'robotiq_2f85']
    for gripper in catalog.grippers():
        assert catalog.backends(gripper) == ['parallel_gripper', 'trajectory']
    assert set(KNOWN_BACKENDS) == set(gateway.BACKENDS)


def test_franka_hand_profiles(limits: dict[str, GripperLimits]) -> None:
    catalog = load_capabilities(CONFIG / 'capabilities.yaml', limits)
    trajectory = catalog.get('franka_hand', 'trajectory')
    assert trajectory.joint == 'finger_joint1'
    assert trajectory.native_units == {'position': 'm', 'speed': 'm/s', 'effort': 'N'}
    assert trajectory.operating_limits == {
        'position': limits['franka_hand'].position,
        'speed': limits['franka_hand'].speed,
        'effort': limits['franka_hand'].effort,
    }
    assert trajectory.completion == limits['franka_hand'].completion
    assert sorted(trajectory.commandable()) == [
        'aperture',
        'aperture_speed',
        'effort',
        'position',
        'speed',
    ]
    assert trajectory['aperture'].command is Command.TRANSLATED
    assert sorted(trajectory.with_observation(Observation.OBSERVABLE)) == ['aperture', 'position']
    assert trajectory.with_observation(Observation.ESTIMATED) == []
    servo = catalog.get('franka_hand', 'parallel_gripper')
    assert sorted(servo.commandable()) == ['aperture', 'position']
    assert servo.unsupported_commands(['position', 'speed', 'effort', 'aperture_speed']) == [
        'speed',
        'effort',
        'aperture_speed',
    ]
    assert list(servo.operating_limits) == ['position']


def test_robotiq_profiles(limits: dict[str, GripperLimits]) -> None:
    catalog = load_capabilities(CONFIG / 'capabilities.yaml', limits)
    trajectory = catalog.get('robotiq_2f85', 'trajectory')
    assert trajectory.native_units == {'position': 'rad', 'speed': 'rad/s', 'effort': 'N*m'}
    assert sorted(trajectory.commandable()) == ['aperture', 'effort', 'position', 'speed']
    assert trajectory.with_observation(Observation.ESTIMATED) == ['aperture']
    assert trajectory.unavailable_observations(
        ['position', 'aperture', 'grasp_force', 'motor_current', 'object_detected', 'effort']
    ) == ['grasp_force', 'motor_current', 'object_detected', 'effort']
    assert sorted(trajectory.with_observation(Observation.UNAVAILABLE)) == [
        'aperture_speed',
        'motor_current',
        'object_detected',
    ]
    servo = catalog.get('robotiq_2f85', 'parallel_gripper')
    assert sorted(servo.commandable()) == ['aperture', 'position']


def test_unknown_profiles_are_reported(limits: dict[str, GripperLimits]) -> None:
    catalog = load_capabilities(CONFIG / 'capabilities.yaml', limits)
    with pytest.raises(UnknownProfileError, match='no capability profile for franka_hand/servo'):
        catalog.get('franka_hand', 'servo')
    with pytest.raises(UnknownProfileError, match='known: franka_hand/parallel_gripper'):
        catalog.get('panda', 'trajectory')


def _set(path: str, value: object) -> Callable[[dict[str, Any]], None]:
    """Return a change that sets ``value`` at a dotted ``path`` (None deletes)."""

    def change(data: dict[str, Any]) -> None:
        *parents, key = path.split('.')
        node = data
        for parent in parents:
            node = node[parent]
        if value is None:
            del node[key]
        else:
            node[key] = value

    return change


FRANKA = 'profiles.franka_hand'
QUANTITIES = f'{FRANKA}.quantities'


@pytest.mark.parametrize(
    'change, message',
    [
        (_set('profiles', None), 'expected a mapping with key "profiles"'),
        (_set('profiles.panda', {'joint': 'x'}), 'panda: no command limits'),
        (_set(f'{FRANKA}.joint', 'finger_joint2'), "grippers.yaml uses 'finger_joint1'"),
        (_set(f'{FRANKA}.backends', {}), 'needs at least one backend'),
        (_set(f'{FRANKA}.backends.velocity', {'native': ['position']}), 'unknown backend'),
        (_set(f'{FRANKA}.backends.trajectory.native', 'position'), 'needs a list'),
        (
            _set(f'{FRANKA}.backends.trajectory.native', ['position', 'position']),
            'lists a quantity twice',
        ),
        (
            _set(f'{FRANKA}.backends.trajectory.native', ['position', 'aperture']),
            'are not native quantities',
        ),
        (_set(f'{QUANTITIES}.effort.unit', 'Nm'), 'unknown unit'),
        (_set(f'{QUANTITIES}.effort.unit', 'N*m'), "grippers.yaml uses 'N'"),
        (_set(f'{QUANTITIES}.grasp_force.unit', 'N*m'), 'is a torque'),
        (_set(f'{QUANTITIES}.motor_current.unit', 'N*m'), 'is a torque'),
        (_set(f'{QUANTITIES}.aperture.unit', 'rad'), 'is a angle'),
        (_set(f'{QUANTITIES}.effort.command', 'none'), 'lists it as native'),
        (_set(f'{QUANTITIES}.aperture.command', 'native'), 'only'),
        (_set(f'{QUANTITIES}.grasp_force.command', 'commanded'), 'is not one of'),
        (_set(f'{QUANTITIES}.aperture.translates', None), '"translates" is required'),
        (_set(f'{QUANTITIES}.grasp_force.translates', 'effort'), '"translates" is required'),
        (_set(f'{QUANTITIES}.aperture.translates', 'aperture'), 'is not a native quantity'),
        (_set(f'{QUANTITIES}.motor_current.observation', 'measured'), 'is not one of'),
        (_set(f'{QUANTITIES}.motor_current.observation', 'observable'), 'source is required'),
        (_set(f'{QUANTITIES}.position.source', None), 'source is required'),
        (_set(f'{QUANTITIES}.object_pose.source', '/evaluator/x'), 'source is required'),
        (_set(f'{QUANTITIES}.position.range', [0, 1]), 'unknown keys'),
        (_set(f'{QUANTITIES}.position.meaning', ''), 'needs a non-empty string'),
        (_set(f'{QUANTITIES}.motor_current', None), 'undescribed quantities'),
        (_set(f'{QUANTITIES}.torque', {'unit': 'N*m'}), 'unknown quantity'),
    ],
)
def test_invalid_configurations_are_rejected(
    raw: dict[str, Any],
    limits: dict[str, GripperLimits],
    change: Callable[[dict[str, Any]], None],
    message: str,
) -> None:
    data = copy.deepcopy(raw)
    change(data)
    with pytest.raises(CapabilityError, match=message):
        parse_capabilities(data, limits)


def test_native_commands_need_command_limits(
    raw: dict[str, Any], limits: dict[str, GripperLimits]
) -> None:
    unsupported = dict(limits, franka_hand=replace(limits['franka_hand'], speed=None))
    with pytest.raises(CapabilityError, match='does not support it'):
        parse_capabilities(raw, unsupported)

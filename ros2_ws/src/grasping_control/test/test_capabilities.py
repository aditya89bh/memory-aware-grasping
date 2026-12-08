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
"""The capability representation rejects contradictory descriptions."""

from dataclasses import replace

from grasping_control.capabilities import (
    CapabilityError,
    Command,
    GripperCapabilities,
    Observation,
    Quantity,
    QUANTITY_DIMENSIONS,
)
from grasping_control.limits import Range
import pytest

POSITION = Quantity(
    'position',
    'm',
    'opening of one finger',
    Command.NATIVE,
    Range(0.0, 0.04, 'm'),
    Observation.OBSERVABLE,
    '/joint_states position',
)


def _quantities(**overrides: Quantity) -> dict[str, Quantity]:
    units = {
        'speed': 'm/s',
        'effort': 'N',
        'aperture': 'm',
        'aperture_speed': 'm/s',
        'grasp_force': 'N',
        'motor_current': 'A',
        'object_detected': 'bool',
        'object_pose': 'pose',
    }
    quantities = {name: Quantity(name, unit, f'the {name}') for name, unit in units.items()}
    quantities['position'] = POSITION
    quantities.update(overrides)
    return quantities


def _profile(**overrides: Quantity) -> GripperCapabilities:
    return GripperCapabilities('gripper', 'backend', 'joint', _quantities(**overrides))


def test_a_complete_profile_reports_its_capabilities() -> None:
    profile = _profile(
        speed=Quantity('speed', 'm/s', 'finger speed', Command.NATIVE, Range(0.01, 0.1, 'm/s')),
        aperture=Quantity(
            'aperture', 'm', 'opening', Command.TRANSLATED, None, Observation.ESTIMATED, 'model'
        ),
        grasp_force=Quantity(
            'grasp_force', 'N', 'contact force', observation=Observation.EVALUATOR_ONLY
        ),
    )
    assert profile.commandable() == ['speed', 'aperture', 'position']
    assert profile.operating_limits == {
        'speed': Range(0.01, 0.1, 'm/s'),
        'position': Range(0.0, 0.04, 'm'),
    }
    assert profile.native_units == {'position': 'm', 'speed': 'm/s', 'effort': 'N'}
    assert profile.with_observation(Observation.ESTIMATED) == ['aperture']
    assert profile.with_observation(Observation.EVALUATOR_ONLY) == ['grasp_force']
    assert profile.unsupported_commands(['position', 'effort', 'torque']) == ['effort', 'torque']
    assert profile.unavailable_observations(['position', 'aperture', 'grasp_force']) == [
        'grasp_force'
    ]
    assert profile['aperture'].observable_by_application
    # A limit can be commanded although the quantity itself is evaluator-only
    # (the simulated actuator effort, for example).
    effort = Quantity(
        'effort', 'N', 'limit', Command.NATIVE, Range(1.0, 2.0, 'N'), Observation.EVALUATOR_ONLY
    )
    assert effort.commandable and not effort.observable_by_application


@pytest.mark.parametrize(
    'quantity, message',
    [
        (lambda: Quantity('torque', 'N*m', 'x'), 'unknown quantity'),
        (lambda: Quantity('effort', 'Nm', 'x'), 'unknown unit'),
        (lambda: Quantity('grasp_force', 'N*m', 'x'), 'is a torque'),
        (lambda: Quantity('aperture', 'rad', 'x'), 'is a angle'),
        (lambda: Quantity('motor_current', 'N', 'x'), 'is a force'),
        (lambda: Quantity('effort', 'N', ''), 'needs a meaning'),
        (lambda: Quantity('effort', 'N', 'x', Command.NATIVE), 'range is required'),
        (
            lambda: Quantity('effort', 'N', 'x', Command.NONE, Range(1.0, 2.0, 'N')),
            'range is required',
        ),
        (
            lambda: Quantity('aperture', 'm', 'x', Command.NATIVE, Range(0.0, 0.1, 'm')),
            'only',
        ),
        (
            lambda: Quantity('effort', 'N', 'x', Command.NATIVE, Range(1.0, 2.0, 'N*m')),
            'range unit',
        ),
        (
            lambda: Quantity('aperture', 'm', 'x', observation=Observation.OBSERVABLE),
            'source is required',
        ),
        (lambda: Quantity('aperture', 'm', 'x', source='/somewhere'), 'source is required'),
    ],
)
def test_contradictory_quantities_are_rejected(quantity: object, message: str) -> None:
    assert callable(quantity)
    with pytest.raises(CapabilityError, match=message):
        quantity()


def test_every_quantity_must_be_described() -> None:
    quantities = _quantities()
    del quantities['motor_current']
    with pytest.raises(CapabilityError, match='undescribed'):
        GripperCapabilities('gripper', 'backend', 'joint', quantities)
    assert set(_quantities()) == set(QUANTITY_DIMENSIONS)


def test_quantities_are_filed_under_their_own_name() -> None:
    with pytest.raises(CapabilityError, match='describes'):
        _profile(aperture=Quantity('aperture_speed', 'm/s', 'x'))


def test_position_must_be_a_native_command() -> None:
    with pytest.raises(CapabilityError, match='native command'):
        _profile(position=replace(POSITION, command=Command.TRANSLATED, command_range=None))


def test_speed_and_effort_follow_the_joint_type() -> None:
    angular = replace(POSITION, unit='rad', command_range=Range(0.0, 0.8, 'rad'))
    with pytest.raises(CapabilityError, match='speed must be in rad/s'):
        _profile(position=angular)
    with pytest.raises(CapabilityError, match='effort must be in N\\*m'):
        _profile(position=angular, speed=Quantity('speed', 'rad/s', 'driver speed'))
    profile = _profile(
        position=angular,
        speed=Quantity('speed', 'rad/s', 'driver speed'),
        effort=Quantity('effort', 'N*m', 'torque limit'),
    )
    assert profile.native_units['effort'] == 'N*m'

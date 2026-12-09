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
"""Application operation support, parameters and observations per profile."""

from collections.abc import Callable
import copy
from pathlib import Path
from typing import Any

from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.capabilities import ApplicationCapabilities
from grasping_control.application.records import Operation
from grasping_control.capabilities import (
    CapabilityError,
    load_capabilities,
    parse_capabilities,
    Quantity,
)
from grasping_control.limits import load_limits
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
LIMITS = load_limits(CONFIG / 'grippers.yaml')
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', LIMITS)
CALIBRATION = CONFIG / 'robotiq_2f85_aperture.yaml'
MOTION = [Operation.OPEN, Operation.MOVE, Operation.GRASP, Operation.RELEASE]


def _franka(backend: str) -> ApplicationCapabilities:
    return ApplicationCapabilities.from_adapter(
        FrankaHandAdapter(CATALOG.get('franka_hand', backend))
    )


def _robotiq(backend: str, calibrated: bool = True) -> ApplicationCapabilities:
    profile = CATALOG.get('robotiq_2f85', backend)
    adapter = (
        RobotiqAdapter.with_calibration(profile, CALIBRATION)
        if calibrated
        else RobotiqAdapter(profile)
    )
    return ApplicationCapabilities.from_adapter(adapter)


ALL = [
    ('franka_hand', 'trajectory'),
    ('franka_hand', 'parallel_gripper'),
    ('robotiq_2f85', 'trajectory'),
    ('robotiq_2f85', 'parallel_gripper'),
]


def _view(gripper: str, backend: str) -> ApplicationCapabilities:
    return _franka(backend) if gripper == 'franka_hand' else _robotiq(backend)


@pytest.mark.parametrize('gripper, backend', ALL)
def test_operations(gripper: str, backend: str) -> None:
    view = _view(gripper, backend)
    assert (view.gripper_id, view.backend_id) == (gripper, backend)
    assert view.supported_operations() == MOTION
    for operation in (Operation.HOLD, Operation.STOP):
        support = view.operations[operation]
        assert not support.supported and 'not validated' in support.reason
    assert view.restrictions  # every backend documents its restrictions


def test_franka_parameters() -> None:
    force_pid = _franka('trajectory').parameters
    assert set(force_pid) == {'aperture', 'speed', 'effort'}
    aperture = force_pid['aperture']
    assert (aperture.limits.low, aperture.limits.high) == (0.0, 0.08)
    assert aperture.unit == 'm' and aperture.semantic is None
    speed, effort = force_pid['speed'], force_pid['effort']
    assert (speed.semantic, speed.unit, speed.default) == ('finger_reference_speed', 'm/s', 0.05)
    assert (speed.limits.low, speed.limits.high) == (0.005, 0.1)
    assert (effort.semantic, effort.unit, effort.default) == (
        'actuator_tendon_force_limit',
        'N',
        20.0,
    )
    assert (effort.limits.low, effort.limits.high) == (2.0, 100.0)
    # The servo backend takes the aperture only.
    assert set(_franka('parallel_gripper').parameters) == {'aperture'}


def test_robotiq_parameters() -> None:
    force_pid = _robotiq('trajectory').parameters
    assert set(force_pid) == {'aperture', 'speed', 'effort'}
    aperture = force_pid['aperture'].limits
    assert aperture.low == 0.0 and aperture.high == pytest.approx(0.0854, abs=5e-4)
    speed, effort = force_pid['speed'], force_pid['effort']
    assert (speed.semantic, speed.unit, speed.default) == ('driver_reference_speed', 'rad/s', 1.0)
    assert (effort.semantic, effort.unit, effort.default) == ('driver_torque_limit', 'N*m', 5.0)
    # Without the calibration there is no aperture to command.
    assert set(_robotiq('trajectory', calibrated=False).parameters) == {'speed', 'effort'}
    assert set(_robotiq('parallel_gripper').parameters) == {'aperture'}


def test_translated_limits_follow_the_native_ones() -> None:
    franka = _franka('trajectory').translated_limits
    assert (franka['aperture_speed'].low, franka['aperture_speed'].high) == (0.01, 0.2)
    assert franka['aperture_speed'].default == 0.1
    assert 'aperture_speed' not in _franka('parallel_gripper').translated_limits
    assert 'aperture_speed' not in _robotiq('trajectory').translated_limits


@pytest.mark.parametrize('gripper, backend', ALL)
def test_observations(gripper: str, backend: str) -> None:
    view = _view(gripper, backend)
    assert view.available_observations() == ['position', 'aperture']
    observations = view.observations()
    assert observations['grasp_force'].value == 'evaluator_only'
    assert observations['object_detected'].value == 'unavailable'
    assert view.native_units['effort'] == ('N' if gripper == 'franka_hand' else 'N*m')


def _data() -> dict[str, Any]:
    with (CONFIG / 'capabilities.yaml').open(encoding='utf-8') as stream:
        return copy.deepcopy(yaml.safe_load(stream))


def _franka_backend(data: dict[str, Any]) -> dict[str, Any]:
    backend: dict[str, Any] = data['profiles']['franka_hand']['backends']['trajectory']
    return backend


@pytest.mark.parametrize(
    'change, message',
    [
        (lambda d: _franka_backend(d)['operations'].append('teleport'), 'unknown operations'),
        (lambda d: _franka_backend(d)['operations'].append('hold'), None),
        (lambda d: _franka_backend(d)['operations'].remove('move'), 'not described'),
        (
            lambda d: d['profiles']['franka_hand']['unsupported_operations'].update(hold=''),
            'needs a reason',
        ),
        (lambda d: _franka_backend(d).update(colour='red'), 'unknown keys'),
        (
            lambda d: d['profiles']['franka_hand']['quantities']['effort'].update(
                semantic='driver_torque_limit'
            ),
            'is in N\\*m, not N',
        ),
        (
            lambda d: d['profiles']['franka_hand']['quantities']['speed'].pop('semantic'),
            'needs the native quantity',
        ),
        (
            lambda d: d['profiles']['franka_hand']['quantities']['aperture'].update(
                semantic='finger_reference_speed'
            ),
            'have a semantic',
        ),
    ],
)
def test_invalid_operation_descriptions(
    change: Callable[[dict[str, Any]], object], message: str | None
) -> None:
    data = _data()
    change(data)
    if message is None:
        # Listing hold as supported is allowed by the schema: it then
        # overrides the reason (it must be validated before anyone does so).
        assert parse_capabilities(data, LIMITS).get('franka_hand', 'trajectory').supports('hold')
        return
    with pytest.raises(CapabilityError, match=message):
        parse_capabilities(data, LIMITS)


def test_semantics_apply_only_to_speed_and_effort() -> None:
    with pytest.raises(CapabilityError, match='have a semantic'):
        Quantity('position', 'm', 'finger', semantic='finger_reference_speed')
    with pytest.raises(CapabilityError, match='unknown semantic'):
        Quantity('speed', 'm/s', 'finger rate', semantic='velocity')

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
"""Command resolution and validation (no ROS 2 graph)."""

from pathlib import Path

from grasping_control.adapters.common import GripperAdapter, NativeCommand
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.protocol import (
    InvalidCommandError,
    OperationRefusedError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    ExecutionStatus,
    GraspCommand,
    NativeParameter,
    Operation,
    RecordError,
)
from grasping_control.application.resolution import CapabilityResolver, ResolutionPolicy
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


class _Franka(FrankaHandAdapter):
    """A stand-in translation (the adapter's own arrives with its integration)."""

    def native_command(
        self, aperture: float, speed: float | None = None, effort: float | None = None
    ) -> NativeCommand:
        return self.native(aperture / 2, speed, effort)


class _Untranslated(GripperAdapter):
    """An adapter without an aperture translation."""

    GRIPPER_ID = 'franka_hand'


def _resolver(backend: str = 'trajectory') -> CapabilityResolver:
    return CapabilityResolver(_Franka(CATALOG.get('franka_hand', backend)))


def _command(*operation: Operation, **fields: object) -> GraspCommand:
    backend = str(fields.pop('backend_id', 'trajectory'))
    kind = operation[0] if operation else Operation.GRASP
    return GraspCommand('c1', kind, 'franka_hand', backend, **fields)  # type: ignore[arg-type]


def _speed(value: float) -> NativeParameter:
    return NativeParameter(value, 'm/s', 'finger_reference_speed')


def _effort(value: float) -> NativeParameter:
    return NativeParameter(value, 'N', 'actuator_tendon_force_limit')


def test_omitted_parameters_take_the_supported_defaults() -> None:
    resolved = _resolver().resolve(_command(aperture_m=0.0))
    assert resolved.defaults_applied == ('speed', 'effort', 'timeout_s')
    assert resolved.speed == _speed(0.05) and resolved.effort == _effort(20.0)
    assert resolved.timeout_s == 8.0
    assert resolved.native == NativeCommand('finger_joint1', 0.0, 0.05, 20.0)
    # The request is kept as it was asked.
    assert resolved.request.speed is None and resolved.request.effort is None


def test_given_parameters_are_kept() -> None:
    command = _command(aperture_m=0.06, speed=_speed(0.01), effort=_effort(60.0), timeout_s=10.0)
    resolved = _resolver().resolve(command)
    assert resolved.defaults_applied == ()
    assert resolved.native == NativeCommand('finger_joint1', 0.03, 0.01, 60.0)


@pytest.mark.parametrize('operation', [Operation.OPEN, Operation.RELEASE])
def test_opening_defaults_to_the_widest(operation: Operation) -> None:
    resolved = _resolver().resolve(_command(operation))
    assert resolved.aperture_m == 0.08 and resolved.native.position == 0.04
    assert resolved.defaults_applied[0] == 'aperture'


def test_the_servo_backend_takes_no_speed_or_effort() -> None:
    resolver = _resolver('parallel_gripper')
    resolved = resolver.resolve(_command(aperture_m=0.0, backend_id='parallel_gripper'))
    assert resolved.speed is None and resolved.effort is None
    assert resolved.native == NativeCommand('finger_joint1', 0.0)
    for name, value in (('speed', _speed(0.05)), ('effort', _effort(20.0))):
        command = _command(aperture_m=0.0, backend_id='parallel_gripper', **{name: value})
        with pytest.raises(UnsupportedOperationError, match=f'no {name} input'):
            resolver.resolve(command)


def test_quantities_are_never_exchanged() -> None:
    torque = NativeParameter(5.0, 'N*m', 'driver_torque_limit')
    with pytest.raises(UnsupportedOperationError, match='never converted') as refused:
        _resolver().resolve(_command(aperture_m=0.0, effort=torque))
    result = refused.value.result
    assert result is not None and result.status is ExecutionStatus.REJECTED
    assert result.errors[0].startswith('unsupported: effort')
    rate = NativeParameter(1.0, 'rad/s', 'driver_reference_speed')
    with pytest.raises(UnsupportedOperationError, match='never converted'):
        _resolver().resolve(_command(aperture_m=0.0, speed=rate))


@pytest.mark.parametrize(
    'fields, field',
    [
        ({'aperture_m': 0.081}, 'aperture'),
        ({'aperture_m': -0.001}, 'aperture'),
        ({'aperture_m': 0.0, 'speed': _speed(0.2)}, 'speed'),
        ({'aperture_m': 0.0, 'speed': _speed(0.001)}, 'speed'),
        ({'aperture_m': 0.0, 'effort': _effort(1.0)}, 'effort'),
        ({'aperture_m': 0.0, 'effort': _effort(101.0)}, 'effort'),
        ({'aperture_m': 0.0, 'timeout_s': 10.5}, 'timeout_s'),
    ],
)
def test_out_of_range_values_are_rejected_not_clipped(
    fields: dict[str, object], field: str
) -> None:
    with pytest.raises(InvalidCommandError, match='out') as refused:
        _resolver().resolve(_command(**fields))
    result = refused.value.result
    assert result is not None and result.errors[0].startswith(f'out_of_range: {field}:')


def test_non_finite_values_never_form_a_command() -> None:
    with pytest.raises(RecordError, match='finite'):
        _command(aperture_m=float('nan'))
    with pytest.raises(RecordError, match='finite'):
        _command(aperture_m=0.0, timeout_s=float('inf'))
    with pytest.raises(RecordError, match='finite'):
        _speed(float('nan'))


def test_unsupported_operations_and_wrong_profiles() -> None:
    for operation in (Operation.HOLD, Operation.STOP):
        with pytest.raises(UnsupportedOperationError, match='not validated'):
            _resolver().resolve(_command(operation))
    other = GraspCommand('c1', Operation.GRASP, 'robotiq_2f85', 'trajectory', 0.0)
    with pytest.raises(InvalidCommandError, match='session is franka_hand/trajectory'):
        _resolver().resolve(other)
    with pytest.raises(InvalidCommandError, match='session is'):
        _resolver().resolve(_command(aperture_m=0.0, backend_id='parallel_gripper'))


def test_without_a_translation_nothing_is_commanded() -> None:
    uncalibrated = CapabilityResolver(RobotiqAdapter(CATALOG.get('robotiq_2f85', 'trajectory')))
    command = GraspCommand('c1', Operation.GRASP, 'robotiq_2f85', 'trajectory', 0.02)
    with pytest.raises(UnsupportedOperationError, match='no aperture translation'):
        uncalibrated.resolve(command)
    plain = CapabilityResolver(_Untranslated(CATALOG.get('franka_hand', 'trajectory')))
    with pytest.raises(OperationRefusedError, match='no aperture translation'):
        plain.resolve(_command(aperture_m=0.0))


def test_the_policy_respects_the_gateway() -> None:
    with pytest.raises(ValueError, match='exceeds the gateway'):
        ResolutionPolicy(default_timeout_s=12.0)
    with pytest.raises(ValueError, match='finite and positive'):
        ResolutionPolicy(default_timeout_s=0.0)
    custom = CapabilityResolver(
        _Franka(CATALOG.get('franka_hand', 'trajectory')),
        ResolutionPolicy(default_timeout_s=3.0, gateway_execution_timeout_s=4.0),
    )
    assert custom.resolve(_command(aperture_m=0.0)).timeout_s == 3.0
    with pytest.raises(InvalidCommandError, match=r'4\.0 s'):
        custom.resolve(_command(aperture_m=0.0, timeout_s=5.0))

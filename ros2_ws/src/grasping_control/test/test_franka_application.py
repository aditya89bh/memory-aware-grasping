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
"""The Franka hand through the common application interface (no ROS 2 graph)."""

from pathlib import Path

from grasping_control.adapters.common import NativeCommand, ReadingStatus
from grasping_control.adapters.franka import FINGER_JOINTS
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.protocol import (
    InvalidCommandError,
    UnsupportedOperationError,
)
from grasping_control.application.records import ExecutionStatus, NativeParameter, Operation
from grasping_control.application.session import GripperSession
from grasping_control.application.testing import FakeObservations, FakeTransport
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


def _session(
    backend: str = 'trajectory',
) -> tuple[GripperSession, FakeTransport, FakeObservations]:
    transport, observations = FakeTransport(), FakeObservations(time=5.0)
    observations.set_positions(FINGER_JOINTS, (0.04, 0.04))
    session = create_session(CATALOG, 'franka_hand', backend, transport, observations)
    return session, transport, observations


def test_the_aperture_is_total_and_in_metres() -> None:
    adapter = create_adapter(CATALOG, 'franka_hand', 'trajectory')
    assert adapter.native_command(0.06) == NativeCommand('finger_joint1', 0.03)
    assert adapter.native_command(0.08, 0.05, 20.0) == NativeCommand(
        'finger_joint1', 0.04, 0.05, 20.0
    )


def test_a_grasp_reaches_the_gateway_in_native_units() -> None:
    session, transport, _ = _session()
    handle = session.grasp(
        0.05,
        NativeParameter(0.02, 'm/s', 'finger_reference_speed'),
        NativeParameter(40.0, 'N', 'actuator_tendon_force_limit'),
    )
    # Speed is the finger's reference rate and effort the tendon force
    # limit, both unchanged; only the aperture is halved.
    assert transport.sent[0].command == NativeCommand('finger_joint1', 0.025, 0.02, 40.0)
    transport.sent[0].succeed(reached=False, stalled=True)
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.SUCCEEDED
    assert result.resolved is not None and result.resolved.aperture_m == 0.05
    assert result.stalled is True  # execution data only; not a grasp


def test_defaults_are_the_gateway_defaults() -> None:
    session, transport, _ = _session()
    session.open()
    assert transport.sent[0].command == NativeCommand('finger_joint1', 0.04, 0.05, 20.0)


def test_the_aperture_is_measured_from_both_fingers() -> None:
    session, _, observations = _session()
    observations.set_positions(FINGER_JOINTS, (0.01, 0.012))
    snapshot = session.get_observations()
    aperture = snapshot.observation['aperture']
    assert aperture.status is ReadingStatus.MEASURED
    assert aperture.value == pytest.approx(0.022)
    assert snapshot.observation['position'].value == pytest.approx(0.01)
    for name in ('speed', 'effort', 'grasp_force', 'motor_current', 'object_detected'):
        assert snapshot.observation[name].value is None, name


def test_gateway_validation_is_reused() -> None:
    session, transport, _ = _session()
    with pytest.raises(InvalidCommandError, match='outside'):
        session.move(0.09)
    with pytest.raises(UnsupportedOperationError, match='never converted'):
        session.grasp(0.0, effort=NativeParameter(5.0, 'N*m', 'driver_torque_limit'))
    servo, servo_transport, _ = _session('parallel_gripper')
    with pytest.raises(UnsupportedOperationError, match='no speed input'):
        servo.grasp(0.0, speed=NativeParameter(0.05, 'm/s', 'finger_reference_speed'))
    servo.grasp(0.0)
    assert servo_transport.sent[0].command == NativeCommand('finger_joint1', 0.0)
    assert transport.sent == []


def test_capabilities_through_the_session() -> None:
    session, _, _ = _session()
    view = session.get_capabilities()
    assert view.supported_operations() == [
        Operation.OPEN,
        Operation.MOVE,
        Operation.GRASP,
        Operation.RELEASE,
    ]
    assert view.parameters['speed'].semantic == 'finger_reference_speed'
    assert view.parameters['effort'].semantic == 'actuator_tendon_force_limit'

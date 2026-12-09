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
"""The Robotiq 2F-85 through the common application interface (no ROS 2 graph)."""

from pathlib import Path

from grasping_control.adapters.common import ReadingStatus
from grasping_control.adapters.robotiq import ApertureCalibration
from grasping_control.application.grippers import create_adapter, create_session
from grasping_control.application.protocol import (
    InvalidCommandError,
    UnsupportedOperationError,
)
from grasping_control.application.records import ExecutionStatus, NativeParameter
from grasping_control.application.session import GripperSession
from grasping_control.application.testing import FakeObservations, FakeTransport
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
CALIBRATION = ApertureCalibration.load(CONFIG / 'robotiq_2f85_aperture.yaml')
JOINT = ('left_driver_joint',)


def _session(
    backend: str = 'trajectory',
) -> tuple[GripperSession, FakeTransport, FakeObservations]:
    transport, observations = FakeTransport(), FakeObservations(time=5.0)
    observations.set_positions(JOINT, (0.0,))
    session = create_session(
        CATALOG, 'robotiq_2f85', backend, transport, observations, config_dir=CONFIG
    )
    return session, transport, observations


def test_the_offline_calibration_is_reused() -> None:
    adapter = create_adapter(CATALOG, 'robotiq_2f85', 'trajectory', CONFIG)
    command = adapter.native_command(0.05)
    assert command.joint == 'left_driver_joint'
    assert command.position == pytest.approx(CALIBRATION.driver_angle(0.05))
    assert adapter.translated_limits()['aperture'].high == CALIBRATION.max_opening


def test_native_speed_and_torque_are_kept() -> None:
    session, transport, _ = _session()
    handle = session.grasp(
        0.03,
        NativeParameter(0.5, 'rad/s', 'driver_reference_speed'),
        NativeParameter(2.5, 'N*m', 'driver_torque_limit'),
    )
    sent = transport.sent[0].command
    assert (sent.speed, sent.effort) == (0.5, 2.5)  # rad/s and N*m, unchanged
    assert sent.position == pytest.approx(CALIBRATION.driver_angle(0.03))
    transport.sent[0].succeed(reached=False, stalled=True)
    result = handle.result()
    assert result is not None and result.status is ExecutionStatus.SUCCEEDED


def test_defaults_are_the_gateway_defaults() -> None:
    session, transport, _ = _session()
    session.open()
    sent = transport.sent[0].command
    assert sent.position == pytest.approx(0.0)
    assert (sent.speed, sent.effort) == (1.0, 5.0)


def test_no_aperture_speed_or_force_is_claimed() -> None:
    session, transport, _ = _session()
    # An opening speed in m/s or a force in N is not a Robotiq quantity.
    with pytest.raises(UnsupportedOperationError, match='never converted'):
        session.grasp(0.0, speed=NativeParameter(0.05, 'm/s', 'finger_reference_speed'))
    with pytest.raises(UnsupportedOperationError, match='never converted'):
        session.grasp(0.0, effort=NativeParameter(20.0, 'N', 'actuator_tendon_force_limit'))
    with pytest.raises(InvalidCommandError, match='outside'):
        session.move(0.09)
    assert transport.sent == []
    assert 'aperture_speed' not in session.get_capabilities().translated_limits
    snapshot = session.get_observations()
    for name in ('aperture_speed', 'grasp_force', 'motor_current', 'object_detected'):
        assert snapshot.observation[name].status is ReadingStatus.UNAVAILABLE, name


def test_the_opening_stays_an_estimate() -> None:
    session, _, observations = _session()
    observations.set_positions(JOINT, (CALIBRATION.driver_angle(0.04),))
    aperture = session.get_observations().observation['aperture']
    assert aperture.status is ReadingStatus.ESTIMATED
    assert aperture.value == pytest.approx(0.04)
    assert 'not exact while the fingers touch an object' in aperture.reason
    position = session.get_observations().observation['position']
    assert position.status is ReadingStatus.MEASURED and position.unit == 'rad'


def test_the_servo_backend() -> None:
    session, transport, _ = _session('parallel_gripper')
    with pytest.raises(UnsupportedOperationError, match='no effort input'):
        session.grasp(0.0, effort=NativeParameter(5.0, 'N*m', 'driver_torque_limit'))
    session.grasp(0.0)
    sent = transport.sent[0].command
    assert sent.position == pytest.approx(CALIBRATION.closed_angle)
    assert (sent.speed, sent.effort) == (None, None)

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
"""The Robotiq 2F-85 adapter (translation only; no ROS 2 graph)."""

import math
from pathlib import Path

from grasping_control.adapters.common import (
    AdapterError,
    CommandRejectedError,
    JointSample,
    NativeCommand,
    ReadingStatus,
)
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_control.units import UnitError
from grasping_control.validation import ErrorCode
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
NAN = math.nan


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


@pytest.fixture
def adapter(catalog: CapabilityCatalog) -> RobotiqAdapter:
    return RobotiqAdapter(catalog.get('robotiq_2f85', 'trajectory'))


def test_the_adapter_is_bound_to_a_robotiq_profile(catalog: CapabilityCatalog) -> None:
    adapter = RobotiqAdapter.from_catalog(catalog, 'parallel_gripper')
    assert adapter.joint == 'left_driver_joint'
    assert adapter.backend == 'parallel_gripper'
    with pytest.raises(AdapterError, match='needs a robotiq_2f85 profile'):
        RobotiqAdapter(catalog.get('franka_hand', 'trajectory'))


def test_native_commands_are_not_converted(adapter: RobotiqAdapter) -> None:
    command = adapter.native(0.4, 1.0, 5.0)
    assert command == NativeCommand('left_driver_joint', 0.4, 1.0, 5.0)
    assert adapter.native(0.4) == NativeCommand('left_driver_joint', 0.4)
    with pytest.raises(UnitError):
        adapter.native(NAN)


def test_the_driver_angle_is_measured(adapter: RobotiqAdapter) -> None:
    sample = JointSample(5.0, ('left_driver_joint',), (0.3,), (NAN,), (NAN,))
    observation = adapter.observe(sample, now=5.1)
    assert observation['position'].status is ReadingStatus.MEASURED
    assert observation['position'].value == pytest.approx(0.3)
    assert observation['position'].unit == 'rad'
    # Without a calibration there is no aperture estimate, not a zero.
    assert observation['aperture'].status is ReadingStatus.UNAVAILABLE
    assert observation['aperture'].value is None
    for quantity in ('speed', 'effort', 'grasp_force', 'motor_current', 'object_detected'):
        assert observation[quantity].status is ReadingStatus.UNAVAILABLE, quantity
        assert observation[quantity].value is None, quantity


@pytest.fixture
def calibrated(catalog: CapabilityCatalog) -> RobotiqAdapter:
    return RobotiqAdapter.with_calibration(
        catalog.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
    )


def _driver(angle: float, stamp: float = 5.0, effort: float = NAN) -> JointSample:
    return JointSample(stamp, ('left_driver_joint',), (angle,), (NAN,), (effort,))


def test_an_opening_becomes_a_driver_angle(calibrated: RobotiqAdapter) -> None:
    calibration = calibrated.calibration
    assert calibration is not None
    command = calibrated.command(0.05, driver_speed=0.5, actuator_torque=2.0)
    assert command.joint == 'left_driver_joint'
    assert 0.3 < command.position < 0.4
    assert calibration.opening(command.position) == pytest.approx(0.05)
    assert (command.speed, command.effort) == (0.5, 2.0)  # rad/s and N*m, unchanged
    assert calibrated.command(calibration.max_opening).position == pytest.approx(0.0)
    assert calibrated.command(0.0).position == pytest.approx(calibration.closed_angle)


def test_openings_outside_the_calibration_are_refused(calibrated: RobotiqAdapter) -> None:
    for opening in (0.09, -0.001):
        with pytest.raises(CommandRejectedError) as raised:
            calibrated.command(opening)
        assert [(e.field, e.code) for e in raised.value.errors] == [
            ('aperture', ErrorCode.OUT_OF_RANGE)
        ]
    with pytest.raises(UnitError):
        calibrated.command(NAN)


def test_without_a_calibration_openings_cannot_be_commanded(adapter: RobotiqAdapter) -> None:
    with pytest.raises(AdapterError, match='no aperture calibration'):
        adapter.command(0.05)


def test_the_opening_is_an_estimate(calibrated: RobotiqAdapter) -> None:
    calibration = calibrated.calibration
    assert calibration is not None
    angle = calibrated.command(0.05).position
    reading = calibrated.observe(_driver(angle), now=5.0)['aperture']
    assert reading.status is ReadingStatus.ESTIMATED
    assert reading.value == pytest.approx(0.05)
    assert 'not exact' in reading.reason
    closed = calibrated.observe(_driver(0.789), now=5.0)['aperture']
    assert (closed.status, closed.value) == (ReadingStatus.ESTIMATED, 0.0)
    assert 'pads against each other' in closed.reason


def test_the_estimate_follows_the_driver_reading(calibrated: RobotiqAdapter) -> None:
    stale = calibrated.observe(_driver(0.3, stamp=5.0), now=7.0)['aperture']
    assert stale.status is ReadingStatus.STALE and stale.value is not None
    missing = calibrated.observe(None, now=7.0)['aperture']
    assert (missing.status, missing.value) == (ReadingStatus.MISSING, None)
    invalid = calibrated.observe(_driver(NAN), now=5.0)['aperture']
    assert (invalid.status, invalid.value) == (ReadingStatus.INVALID, None)
    negative = calibrated.observe(_driver(-0.05), now=5.0)['aperture']
    assert negative.status is ReadingStatus.INVALID
    assert calibrated.observe(_driver(-0.0051), now=5.0)['aperture'].status is (
        ReadingStatus.INVALID
    )
    at_stop = calibrated.observe(_driver(-1.6e-3), now=5.0)['aperture']
    assert at_stop.status is ReadingStatus.ESTIMATED and 'at the open stop' in at_stop.reason
    assert calibrated.calibration is not None
    assert at_stop.value == calibrated.calibration.max_opening
    assert at_stop.value == calibrated.observe(_driver(0.0), now=5.0)['aperture'].value


def test_torque_is_never_reported_as_current_or_object_status(
    calibrated: RobotiqAdapter,
) -> None:
    # Even if the joint state carried an effort, it is not a measurement the
    # profile provides, and it is never turned into a current or a detection.
    observation = calibrated.observe(_driver(0.4, effort=3.0), now=5.0)
    for quantity in ('effort', 'motor_current', 'object_detected', 'grasp_force'):
        assert observation[quantity].status is ReadingStatus.UNAVAILABLE, quantity
        assert observation[quantity].value is None, quantity
    assert observation['motor_current'].unit == 'A'
    assert observation['effort'].unit == 'N*m'


def test_the_calibration_must_be_for_the_driver(catalog: CapabilityCatalog) -> None:
    calibration = RobotiqAdapter.with_calibration(
        catalog.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
    ).calibration
    assert calibration is not None
    other = type(calibration)('right_driver_joint', calibration.mapping)
    with pytest.raises(AdapterError, match='calibration is for right_driver_joint'):
        RobotiqAdapter(catalog.get('robotiq_2f85', 'trajectory'), other)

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
"""Production position observations: validity, units, raw values and provenance (04B C01)."""

import math
from pathlib import Path

from grasping_control.adapters.common import JointSample, ReadingStatus
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.records import ObservationSnapshot, Stamp
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_control.sensing.calibration import (
    CalibrationError,
    load_calibrations,
    parse_calibrations,
    SensingCalibration,
)
from grasping_control.sensing.observations import position_observation, SensingInputError
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
NAN = math.nan
FINGERS = ('finger_joint1', 'finger_joint2')


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


@pytest.fixture(scope='module')
def calibrations() -> dict[str, SensingCalibration]:
    return load_calibrations(CONFIG / 'adaptive_sensing.yaml')


@pytest.fixture
def franka(catalog: CapabilityCatalog) -> FrankaHandAdapter:
    return FrankaHandAdapter(catalog.get('franka_hand', 'trajectory'))


@pytest.fixture
def robotiq(catalog: CapabilityCatalog) -> RobotiqAdapter:
    return RobotiqAdapter.with_calibration(
        catalog.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
    )


def _snapshot(adapter: object, sample: JointSample | None, now: float) -> ObservationSnapshot:
    return ObservationSnapshot(
        adapter.observe(sample, now),  # type: ignore[attr-defined]
        adapter.backend,  # type: ignore[attr-defined]
        Stamp(100.0, 1.7e9),
    )


def _fingers(first: float, second: float, stamp: float = 10.0) -> JointSample:
    return JointSample(stamp, FINGERS, (first, second), (NAN, NAN), (NAN, NAN))


def _driver(angle: float, stamp: float = 10.0) -> JointSample:
    return JointSample(stamp, ('left_driver_joint',), (angle,), (NAN,), (NAN,))


def test_the_calibration_matches_the_04a_measurements(
    calibrations: dict[str, SensingCalibration],
) -> None:
    franka, robotiq = calibrations['franka_hand'], calibrations['robotiq_2f85']
    assert (franka.joint, franka.unit, franka.closing_sign) == ('finger_joint1', 'm', -1.0)
    assert (franka.closed_stop, franka.closed_stop_tolerance) == (0.0, 0.0005)
    assert franka.mechanical_stop is None  # the model's limit is soft (04A blocker 5)
    assert (robotiq.joint, robotiq.unit, robotiq.closing_sign) == ('left_driver_joint', 'rad', 1.0)
    assert (robotiq.closed_stop, robotiq.closed_stop_tolerance) == (0.776, 0.02)
    assert robotiq.mechanical_stop == 0.789
    assert robotiq.at_closed_stop(0.789) and robotiq.at_closed_stop(0.757)
    assert not robotiq.at_closed_stop(0.70)
    assert franka.at_closed_stop(0.0004) and franka.at_closed_stop(-0.002)
    assert not franka.at_closed_stop(0.002)
    assert franka.to_closed_stop(0.01) == pytest.approx(0.01)
    assert robotiq.closing(-0.1) == pytest.approx(-0.1)


def test_the_calibration_rejects_other_versions_and_bad_entries() -> None:
    data = yaml.safe_load((CONFIG / 'adaptive_sensing.yaml').read_text(encoding='utf-8'))
    with pytest.raises(CalibrationError, match='version'):
        parse_calibrations({**data, 'version': 'sensing-calibration-v0'})
    broken = {**data, 'grippers': {'franka_hand': {**data['grippers']['franka_hand']}}}
    del broken['grippers']['franka_hand']['closed_stop']
    with pytest.raises(CalibrationError, match='closed_stop'):
        parse_calibrations(broken)
    wrong = {**data, 'grippers': {'x': {**data['grippers']['franka_hand'], 'closing_sign': 0}}}
    with pytest.raises(CalibrationError, match='closing_sign'):
        parse_calibrations(wrong)
    backwards = {**data, 'grippers': {'x': {**data['grippers']['franka_hand'], 'open_stop': -1}}}
    with pytest.raises(CalibrationError, match='closing direction'):
        parse_calibrations(backwards)


def test_a_measured_position_keeps_its_stamp_unit_and_provenance(
    franka: FrankaHandAdapter, calibrations: dict[str, SensingCalibration]
) -> None:
    observed = position_observation(
        _snapshot(franka, _fingers(0.012, 0.012), 10.02), calibrations['franka_hand']
    )
    assert observed.valid and observed.value == observed.raw == 0.012
    assert (observed.stamp, observed.unit, observed.joint) == (10.0, 'm', 'finger_joint1')
    assert observed.age == pytest.approx(0.02)
    assert observed.received == Stamp(100.0, 1.7e9)
    assert (observed.backend_id, observed.source, observed.clock) == (
        'trajectory',
        '/joint_states',
        'ros',
    )
    assert observed.calibration_version == 'sensing-calibration-v1'
    record = observed.to_dict()
    assert record['status'] == 'measured' and record['valid'] is True
    assert str(record['provenance']).startswith('stock joint position')


@pytest.mark.parametrize(
    ('sample', 'now', 'status'),
    [
        (None, 10.0, ReadingStatus.MISSING),
        (_driver(NAN), 10.0, ReadingStatus.INVALID),
        (_driver(0.4), 12.0, ReadingStatus.STALE),
        (_driver(0.4), 9.0, ReadingStatus.INVALID),  # stamped in the future
        (_driver(0.9), 10.0, ReadingStatus.OUT_OF_RANGE),
        (JointSample(10.0, ('other',), (0.1,)), 10.0, ReadingStatus.MISSING),
    ],
)
def test_an_unusable_reading_is_kept_but_not_valid(
    robotiq: RobotiqAdapter,
    calibrations: dict[str, SensingCalibration],
    sample: JointSample | None,
    now: float,
    status: ReadingStatus,
) -> None:
    observed = position_observation(_snapshot(robotiq, sample, now), calibrations['robotiq_2f85'])
    assert observed.status is status
    assert not observed.valid and observed.value is None
    assert observed.reason
    if status in (ReadingStatus.STALE, ReadingStatus.OUT_OF_RANGE):
        assert observed.raw is not None  # the raw value is kept, never clipped
    else:
        assert observed.raw is None


def test_a_franka_finger_past_the_soft_limit_is_out_of_range_with_its_raw_value(
    franka: FrankaHandAdapter, calibrations: dict[str, SensingCalibration]
) -> None:
    observed = position_observation(
        _snapshot(franka, _fingers(-0.009, -0.009), 10.0), calibrations['franka_hand']
    )
    assert observed.status is ReadingStatus.OUT_OF_RANGE and observed.raw == -0.009
    assert observed.value is None


def test_a_mismatched_calibration_is_a_configuration_error(
    franka: FrankaHandAdapter, calibrations: dict[str, SensingCalibration]
) -> None:
    snapshot = _snapshot(franka, _fingers(0.01, 0.01), 10.0)
    with pytest.raises(SensingInputError, match='calibration of robotiq_2f85'):
        position_observation(snapshot, calibrations['robotiq_2f85'])
    other_unit = SensingCalibration('franka_hand', 'finger_joint1', 'mm', -1.0, 0.0, 0.5, 40.0)
    with pytest.raises(SensingInputError, match='in m, the calibration in mm'):
        position_observation(snapshot, other_unit)

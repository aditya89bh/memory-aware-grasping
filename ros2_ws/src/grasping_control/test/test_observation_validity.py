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
Observation validity: raw joint positions against the profile's joint range.

Out-of-range values are kept unchanged and flagged, never clipped; values
just past a range (a joint resting on its mechanical stop) stay measured
with a reason. Covers invalid positions with stale, future-stamped, missing
and delayed observations (assignment 04A, A).
"""

import math
from pathlib import Path

from grasping_control.adapters.common import JointSample, Reading, ReadingStatus
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.evidence import aperture_evidence, Validity
from grasping_control.application.records import ObservationSnapshot, Stamp
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
NAN = math.nan
FINGERS = ('finger_joint1', 'finger_joint2')


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


@pytest.fixture
def franka(catalog: CapabilityCatalog) -> FrankaHandAdapter:
    return FrankaHandAdapter(catalog.get('franka_hand', 'trajectory'))


@pytest.fixture
def robotiq(catalog: CapabilityCatalog) -> RobotiqAdapter:
    return RobotiqAdapter.with_calibration(
        catalog.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
    )


def _fingers(first: float, second: float, stamp: float = 10.0) -> JointSample:
    return JointSample(stamp, FINGERS, (first, second), (NAN, NAN), (NAN, NAN))


def _driver(angle: float, stamp: float = 10.0) -> JointSample:
    return JointSample(stamp, ('left_driver_joint',), (angle,), (NAN,), (NAN,))


# --- Franka hand: finger range [0, 0.04] m, stop tolerance 1 mm per finger.


def test_the_tolerance_comes_from_the_profile_range(franka: FrankaHandAdapter) -> None:
    position = franka.limits.position
    assert (position.low, position.high) == (0.0, 0.04)
    assert franka.beyond_range(0.02) == 0.0
    assert franka.beyond_range(-0.0005) == pytest.approx(0.0005)
    assert franka.beyond_range(0.0415) == pytest.approx(0.0015)


def test_fingers_on_the_closed_stop_are_measured_raw(franka: FrankaHandAdapter) -> None:
    # The 03C empty closures: about -0.63 mm per finger under 20 N.
    observation = franka.observe(_fingers(-0.00063, -0.00063), now=10.0)
    position, aperture = observation['position'], observation['aperture']
    assert position.status is ReadingStatus.MEASURED
    assert position.value == -0.00063  # not clipped to 0
    assert 'mechanical stop' in position.reason
    assert aperture.status is ReadingStatus.MEASURED
    assert aperture.value == pytest.approx(-0.00126)  # the raw sum, negative
    assert aperture.current and 'mechanical stop' in aperture.reason


def test_fingers_far_past_the_stop_are_out_of_range(franka: FrankaHandAdapter) -> None:
    # The 03D ejections: fingers crossed by several mm.
    observation = franka.observe(_fingers(-0.0135, -0.0135), now=10.0)
    for quantity, value in (('position', -0.0135), ('aperture', -0.027)):
        reading = observation[quantity]
        assert reading.status is ReadingStatus.OUT_OF_RANGE, quantity
        assert reading.value == pytest.approx(value), quantity  # kept, never clipped
        assert not reading.current, quantity
        assert 'beyond the joint range' in reading.reason, quantity


def test_one_finger_out_of_range_makes_the_aperture_out_of_range(
    franka: FrankaHandAdapter,
) -> None:
    observation = franka.observe(_fingers(0.02, 0.046), now=10.0)
    assert observation['position'].status is ReadingStatus.MEASURED  # finger_joint1 is fine
    aperture = observation['aperture']
    assert aperture.status is ReadingStatus.OUT_OF_RANGE
    assert aperture.value == pytest.approx(0.066)
    assert 'finger_joint2' in aperture.reason


def test_the_open_stop_is_tolerated(franka: FrankaHandAdapter) -> None:
    observation = franka.observe(_fingers(0.040005, 0.040005), now=10.0)  # 03C: 80.01 mm
    assert observation['aperture'].status is ReadingStatus.MEASURED
    assert observation['aperture'].value == pytest.approx(0.08001)


def test_out_of_range_and_stale_keeps_both_reasons(franka: FrankaHandAdapter) -> None:
    observation = franka.observe(_fingers(-0.01, -0.01, stamp=10.0), now=12.0)
    reading = observation['position']
    assert reading.status is ReadingStatus.OUT_OF_RANGE
    assert 's old' in reading.reason and 'beyond the joint range' in reading.reason


def test_out_of_range_with_a_missing_finger(franka: FrankaHandAdapter) -> None:
    sample = JointSample(10.0, ('finger_joint1',), (-0.01,), (NAN,), (NAN,))
    observation = franka.observe(sample, now=10.0)
    assert observation['position'].status is ReadingStatus.OUT_OF_RANGE
    assert observation['aperture'].status is ReadingStatus.MISSING
    assert observation['aperture'].value is None


@pytest.mark.parametrize(
    'sample, now, status',
    [
        (_fingers(-0.01, -0.01, stamp=10.5), 10.0, ReadingStatus.INVALID),  # future stamp
        (_fingers(-0.01, -0.01, stamp=math.nan), 10.0, ReadingStatus.INVALID),
        (None, 10.0, ReadingStatus.MISSING),
    ],
)
def test_an_unusable_sample_wins_over_its_values(
    franka: FrankaHandAdapter, sample: JointSample | None, now: float, status: ReadingStatus
) -> None:
    for quantity in ('position', 'aperture'):
        reading = franka.observe(sample, now)[quantity]
        assert reading.status is status
        assert reading.value is None


@pytest.mark.parametrize(
    'delay, status',
    [
        (0.0, ReadingStatus.MEASURED),
        (-0.008, ReadingStatus.MEASURED),  # /clock a few steps behind the sample
        (0.99, ReadingStatus.MEASURED),
        (1.01, ReadingStatus.STALE),  # beyond the gateway's 1 s joint-state timeout
    ],
)
def test_simulation_clock_delays(
    franka: FrankaHandAdapter, delay: float, status: ReadingStatus
) -> None:
    assert franka.max_age == 1.0  # DEFAULT_MAX_AGE, the readiness limit
    observation = franka.observe(_fingers(0.01, 0.01, stamp=10.0), now=10.0 + delay)
    assert observation['aperture'].status is status
    assert observation['aperture'].value == pytest.approx(0.02)


# --- Robotiq 2F-85: driver range [0, 0.8] rad, stop tolerance 5e-3 rad.


def test_the_saturated_opening_states_the_squeeze(robotiq: RobotiqAdapter) -> None:
    # Closing on nothing at 5 N*m the linkage stops the driver at 0.789 rad.
    observation = robotiq.observe(_driver(0.789), now=10.0)
    driver, opening = observation['position'], observation['aperture']
    assert driver == Reading(ReadingStatus.MEASURED, 'rad', 0.789)
    assert opening.status is ReadingStatus.ESTIMATED
    assert opening.value == 0.0  # the pads touch: physically 0
    assert 'pads against each other' in opening.reason
    assert '0.0130 rad past the calibrated contact angle' in opening.reason


def test_the_open_stop_is_measured(robotiq: RobotiqAdapter) -> None:
    observation = robotiq.observe(_driver(-0.0016), now=10.0)
    assert observation['position'].status is ReadingStatus.MEASURED
    assert observation['position'].value == -0.0016
    assert observation['aperture'].status is ReadingStatus.ESTIMATED
    assert robotiq.calibration is not None
    assert observation['aperture'].value == robotiq.calibration.max_opening


@pytest.mark.parametrize('angle', [-0.006, 0.806, 1.2])
def test_a_driver_out_of_range_has_no_opening(robotiq: RobotiqAdapter, angle: float) -> None:
    observation = robotiq.observe(_driver(angle), now=10.0)
    driver, opening = observation['position'], observation['aperture']
    assert driver.status is ReadingStatus.OUT_OF_RANGE
    assert driver.value == angle
    assert opening.status is ReadingStatus.INVALID
    assert opening.value is None
    assert 'out-of-range driver angle' in opening.reason


# --- Evidence and records.


def test_out_of_range_readings_are_invalid_evidence(franka: FrankaHandAdapter) -> None:
    good = franka.observe(_fingers(0.01, 0.01), now=10.0)
    bad = franka.observe(_fingers(-0.01, -0.01), now=10.0)
    snapshots = [
        ObservationSnapshot(good, 'trajectory', Stamp.now()),
        ObservationSnapshot(bad, 'trajectory', Stamp.now()),
    ]
    evidence = aperture_evidence(snapshots)
    assert evidence.validity is Validity.INVALID
    assert 'minimum' not in evidence.info  # no statistics from unusable readings


def test_an_out_of_range_reading_needs_a_value_and_a_reason() -> None:
    with pytest.raises(ValueError, match='needs a finite value'):
        Reading(ReadingStatus.OUT_OF_RANGE, 'm', reason='beyond')
    with pytest.raises(ValueError, match='needs a reason'):
        Reading(ReadingStatus.OUT_OF_RANGE, 'm', -0.01)

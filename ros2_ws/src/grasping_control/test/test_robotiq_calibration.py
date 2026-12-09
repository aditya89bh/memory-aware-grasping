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
The Robotiq 2F-85 aperture calibration: shape, inverse and accuracy.

An evaluator test: it regenerates the table with headless MuJoCo and
measures the estimate against simulator ground truth during contact.
"""

import copy
from itertools import pairwise
from pathlib import Path
from typing import Any

from grasping_control.adapters.robotiq import ApertureCalibration, CalibrationError
from grasping_simulation import aperture_calibration
import numpy as np
import pytest
import yaml

TABLE = Path(__file__).resolve().parents[1] / 'config' / 'robotiq_2f85_aperture.yaml'
# Documented accuracy (docs/architecture/adapter-foundation-results.md).
FREE_MOTION_ERROR = 1e-4  # m, between samples and against regeneration
CONTACT_ERROR = 2.5e-3  # m, estimate against the object width at rest


@pytest.fixture(scope='module')
def raw() -> dict[str, Any]:
    with TABLE.open(encoding='utf-8') as stream:
        data: dict[str, Any] = yaml.safe_load(stream)
    return data


@pytest.fixture(scope='module')
def calibration() -> ApertureCalibration:
    return ApertureCalibration.load(TABLE)


def test_the_opening_decreases_from_open_to_closed(calibration: ApertureCalibration) -> None:
    assert calibration.joint == 'left_driver_joint'
    assert calibration.max_opening == pytest.approx(0.0854, abs=5e-4)  # 85 mm stroke
    assert 0.77 < calibration.closed_angle < 0.79
    assert calibration.opening(calibration.closed_angle) == 0.0
    openings = calibration.mapping.outputs
    assert all(b < a for a, b in pairwise(openings))


def test_forward_and_inverse_agree(calibration: ApertureCalibration) -> None:
    for angle in np.linspace(0.0, calibration.closed_angle, 97):
        opening = calibration.opening(float(angle))
        assert calibration.driver_angle(opening) == pytest.approx(angle, abs=1e-9)
    for opening in np.linspace(0.0, calibration.max_opening, 97):
        angle = calibration.driver_angle(float(opening))
        assert calibration.opening(angle) == pytest.approx(opening, abs=1e-12)


def test_outside_the_calibration_nothing_is_extrapolated(calibration: ApertureCalibration) -> None:
    with pytest.raises(ValueError, match='outside'):
        calibration.opening(0.8)
    with pytest.raises(ValueError, match='outside'):
        calibration.driver_angle(0.09)


def test_the_table_matches_the_model(calibration: ApertureCalibration) -> None:
    points = aperture_calibration.measure_free_motion(step=0.05)
    for angle, gap in points[:-1]:  # the last point is the pads touching
        assert calibration.opening(angle) == pytest.approx(gap, abs=FREE_MOTION_ERROR)


def test_contact_estimates_are_bounded_but_not_exact(calibration: ApertureCalibration) -> None:
    angles = list(calibration.mapping.inputs)
    openings = list(calibration.mapping.outputs)
    checks = aperture_calibration.contact_checks(angles, openings)
    errors = {check.object_name: check.estimate - check.width for check in checks}
    assert all(abs(error) < CONTACT_ERROR for error in errors.values()), errors
    # The adaptive fingers make the free-motion estimate wrong in contact.
    assert max(abs(error) for error in errors.values()) > 5e-4, errors


@pytest.mark.parametrize(
    'key, value, message',
    [
        ('input_unit', 'deg', 'from rad to m'),
        ('output_unit', 'mm', 'from rad to m'),
        ('joint', '', 'joint name'),
        ('opening', None, 'needs lists'),
        ('driver_angle', [0.0, 0.1], 'as many inputs as outputs'),
    ],
)
def test_invalid_calibrations_are_rejected(
    raw: dict[str, Any], key: str, value: object, message: str
) -> None:
    data = copy.deepcopy(raw)
    data[key] = value
    with pytest.raises(CalibrationError, match=message):
        ApertureCalibration.from_data(data)


def test_non_monotonic_or_partial_tables_are_rejected(raw: dict[str, Any]) -> None:
    bumpy = copy.deepcopy(raw)
    bumpy['opening'][5] = bumpy['opening'][3]
    with pytest.raises(CalibrationError, match='monotonic'):
        ApertureCalibration.from_data(bumpy)
    rising = copy.deepcopy(raw)
    rising['opening'] = rising['opening'][::-1]
    with pytest.raises(CalibrationError, match='must decrease'):
        ApertureCalibration.from_data(rising)
    partial = copy.deepcopy(raw)
    partial['driver_angle'] = partial['driver_angle'][:-1]
    partial['opening'] = partial['opening'][:-1]
    with pytest.raises(CalibrationError, match='pads touching'):
        ApertureCalibration.from_data(partial)

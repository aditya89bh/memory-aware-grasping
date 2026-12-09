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
"""Unit conversions: exact where defined, refused where not."""

import math

from grasping_control.units import (
    aperture_from_finger,
    aperture_speed_from_finger_speed,
    convert,
    finger_from_aperture,
    finger_speed_from_aperture_speed,
    PiecewiseLinear,
    UnitError,
)
import pytest


@pytest.mark.parametrize(
    'value, from_unit, to_unit, expected',
    [
        (0.085, 'm', 'mm', 85.0),
        (85.0, 'mm', 'm', 0.085),
        (0.05, 'm/s', 'mm/s', 50.0),
        (150.0, 'mm/s', 'm/s', 0.15),
        (math.pi, 'rad', 'deg', 180.0),
        (90.0, 'deg/s', 'rad/s', math.pi / 2),
        (5.0, 'N*m', 'N*m', 5.0),
    ],
)
def test_scale_conversions(value: float, from_unit: str, to_unit: str, expected: float) -> None:
    assert convert(value, from_unit, to_unit) == pytest.approx(expected)
    assert convert(convert(value, from_unit, to_unit), to_unit, from_unit) == pytest.approx(value)


@pytest.mark.parametrize(
    'from_unit, to_unit',
    [('N', 'N*m'), ('N*m', 'N'), ('N*m', 'A'), ('A', 'N'), ('m', 'rad'), ('rad/s', 'm/s')],
)
def test_conversions_between_dimensions_are_refused(from_unit: str, to_unit: str) -> None:
    with pytest.raises(UnitError, match='no relationship is defined'):
        convert(1.0, from_unit, to_unit)


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, '1.0', None])
def test_invalid_values_are_refused(value: object) -> None:
    with pytest.raises(UnitError):
        convert(value, 'm', 'mm')  # type: ignore[arg-type]
    with pytest.raises(UnitError):
        aperture_from_finger(value)  # type: ignore[arg-type]


def test_unknown_units_are_refused() -> None:
    with pytest.raises(UnitError, match='unknown unit'):
        convert(1.0, 'inch', 'm')


def test_total_and_finger_positions_and_speeds() -> None:
    assert aperture_from_finger(0.04) == pytest.approx(0.08)
    assert finger_from_aperture(0.08) == pytest.approx(0.04)
    assert finger_from_aperture(aperture_from_finger(0.0123)) == pytest.approx(0.0123)
    assert aperture_speed_from_finger_speed(0.05) == pytest.approx(0.1)
    assert finger_speed_from_aperture_speed(0.1) == pytest.approx(0.05)
    assert aperture_from_finger(0.01, fingers=1) == pytest.approx(0.01)


def test_piecewise_linear_mapping_and_inverse() -> None:
    mapping = PiecewiseLinear.from_points([0.0, 0.4, 0.8], [0.085, 0.05, 0.0])
    assert not mapping.increasing
    assert mapping.output_range == (0.0, 0.085)
    assert mapping.forward(0.2) == pytest.approx(0.0675)
    assert mapping.forward(0.8) == pytest.approx(0.0)
    assert mapping.inverse(0.0675) == pytest.approx(0.2)
    assert mapping.inverse(0.085) == pytest.approx(0.0)
    for angle in (0.0, 0.13, 0.4, 0.61, 0.8):
        assert mapping.inverse(mapping.forward(angle)) == pytest.approx(angle)
    rising = PiecewiseLinear.from_points([0.0, 1.0], [0.0, 2.0])
    assert rising.inverse(1.0) == pytest.approx(0.5)


def test_mappings_are_never_extrapolated() -> None:
    mapping = PiecewiseLinear.from_points([0.0, 0.8], [0.085, 0.0])
    with pytest.raises(UnitError, match='outside the mapped range'):
        mapping.forward(0.81)
    with pytest.raises(UnitError, match='outside the mapped range'):
        mapping.inverse(0.09)
    with pytest.raises(UnitError):
        mapping.forward(math.nan)


@pytest.mark.parametrize(
    'inputs, outputs, message',
    [
        ([0.0], [1.0], 'at least two points'),
        ([0.0, 1.0], [1.0], 'at least two points'),
        ([0.0, 0.0], [1.0, 2.0], 'strictly increasing'),
        ([1.0, 0.0], [1.0, 2.0], 'strictly increasing'),
        ([0.0, 1.0, 2.0], [0.0, 1.0, 0.5], 'strictly monotonic'),
        ([0.0, 1.0, 2.0], [0.0, 1.0, 1.0], 'strictly monotonic'),
        ([0.0, math.nan], [0.0, 1.0], 'finite'),
    ],
)
def test_invalid_mappings_are_refused(
    inputs: list[float], outputs: list[float], message: str
) -> None:
    with pytest.raises(UnitError, match=message):
        PiecewiseLinear.from_points(inputs, outputs)

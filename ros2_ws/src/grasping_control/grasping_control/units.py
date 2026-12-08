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
Unit conversions for the gripper adapters.

**Internal and replaceable.** Only conversions with an exact or a
documented relationship are provided:

- scale changes within one dimension (m and mm, rad and deg, and their
  speeds);
- total aperture and per-finger position (and their speeds) for grippers
  whose fingers move symmetrically;
- a monotonic, piecewise-linear mapping (``PiecewiseLinear``) for
  calibrated relations such as a driver angle and an opening width.

Force and torque are **never** converted into each other: the relation
between an actuator torque and a contact force depends on the finger
geometry and the contact, and is not modelled. ``convert`` refuses every
conversion between dimensions. Every function rejects non-finite input
instead of passing a NaN on.
"""

from __future__ import annotations

from bisect import bisect_right
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
import math


class UnitError(ValueError):
    """A conversion is not defined or its input is invalid."""


# Scale of each unit relative to its dimension's base unit.
_SCALES = {
    'm': ('length', 1.0),
    'mm': ('length', 1e-3),
    'rad': ('angle', 1.0),
    'deg': ('angle', math.pi / 180.0),
    'm/s': ('linear speed', 1.0),
    'mm/s': ('linear speed', 1e-3),
    'rad/s': ('angular speed', 1.0),
    'deg/s': ('angular speed', math.pi / 180.0),
    'N': ('force', 1.0),
    'N*m': ('torque', 1.0),
    'A': ('current', 1.0),
}


def finite(value: float, what: str = 'value') -> float:
    """Return ``value`` as a float; UnitError unless it is a finite number."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise UnitError(f'{what} must be a number, got {value!r}')
    number = float(value)
    if not math.isfinite(number):
        raise UnitError(f'{what} must be finite, got {number}')
    return number


def convert(value: float, from_unit: str, to_unit: str) -> float:
    """
    Convert ``value`` between two units of the same dimension.

    Raises UnitError for an unknown unit, for units of different dimensions
    (for example N and N*m: no relationship is defined) and for non-finite
    values.
    """
    number = finite(value)
    try:
        from_dimension, from_scale = _SCALES[from_unit]
        to_dimension, to_scale = _SCALES[to_unit]
    except KeyError as error:
        raise UnitError(f'unknown unit {error.args[0]!r}') from None
    if from_dimension != to_dimension:
        raise UnitError(
            f'cannot convert {from_unit} ({from_dimension}) to {to_unit} ({to_dimension}): '
            'no relationship is defined'
        )
    return number * from_scale / to_scale


def aperture_from_finger(finger: float, fingers: int = 2) -> float:
    """Return the total aperture of ``fingers`` symmetric fingers at ``finger`` each."""
    return finite(finger, 'finger position') * fingers


def finger_from_aperture(aperture: float, fingers: int = 2) -> float:
    """Return the per-finger position giving a total ``aperture``."""
    return finite(aperture, 'aperture') / fingers


def aperture_speed_from_finger_speed(speed: float, fingers: int = 2) -> float:
    """Return the aperture rate of ``fingers`` symmetric fingers at ``speed`` each."""
    return finite(speed, 'finger speed') * fingers


def finger_speed_from_aperture_speed(speed: float, fingers: int = 2) -> float:
    """Return the per-finger speed giving an aperture rate ``speed``."""
    return finite(speed, 'aperture speed') / fingers


@dataclass(frozen=True)
class PiecewiseLinear:
    """
    A strictly monotonic mapping given by sample points, with its inverse.

    Between samples, values are interpolated linearly. Inputs outside the
    sampled range are rejected, never extrapolated.
    """

    inputs: tuple[float, ...]
    outputs: tuple[float, ...]

    @classmethod
    def from_points(cls, inputs: Sequence[float], outputs: Sequence[float]) -> PiecewiseLinear:
        """Return the mapping; UnitError unless the points are finite and strictly monotonic."""
        if len(inputs) != len(outputs) or len(inputs) < 2:
            raise UnitError('a mapping needs at least two points, as many inputs as outputs')
        xs = tuple(finite(x, 'input') for x in inputs)
        ys = tuple(finite(y, 'output') for y in outputs)
        if any(b <= a for a, b in pairwise(xs)):
            raise UnitError('mapping inputs must be strictly increasing')
        steps = [b - a for a, b in pairwise(ys)]
        if not (all(step > 0 for step in steps) or all(step < 0 for step in steps)):
            raise UnitError('mapping outputs must be strictly monotonic')
        return cls(xs, ys)

    @property
    def increasing(self) -> bool:
        """Return whether outputs increase with inputs."""
        return self.outputs[-1] > self.outputs[0]

    @property
    def output_range(self) -> tuple[float, float]:
        """Return the smallest and largest output."""
        return (min(self.outputs), max(self.outputs))

    @staticmethod
    def _interpolate(xs: Sequence[float], ys: Sequence[float], x: float) -> float:
        if not xs[0] <= x <= xs[-1]:
            raise UnitError(f'{x} is outside the mapped range [{xs[0]}, {xs[-1]}]')
        index = min(bisect_right(xs, x), len(xs) - 1)
        x0, x1, y0, y1 = xs[index - 1], xs[index], ys[index - 1], ys[index]
        y = y0 + (y1 - y0) * (x - x0) / (x1 - x0)
        # Rounding must not leave the segment (or the mapped range).
        return min(max(y, min(y0, y1)), max(y0, y1))

    def forward(self, value: float) -> float:
        """Map an input to its output."""
        return self._interpolate(self.inputs, self.outputs, finite(value))

    def inverse(self, value: float) -> float:
        """Map an output back to its input."""
        if self.increasing:
            return self._interpolate(self.outputs, self.inputs, finite(value))
        return self._interpolate(self.outputs[::-1], self.inputs[::-1], finite(value))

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
Beam-path check of a bench laser verdict (05C), ``bench-beam-path/1``.

**EXPERIMENTAL.** The criterion ``bench-laser-retention/1`` measures
displacement relative to a reference each beam takes at rest. If something
other than the object stands in a beam from before the reference (a cable,
a tool, a misplaced fixture), the beam measures that and stays "within"
whatever the object does: a lost object could be confirmed as retained.
The criterion cannot see this; this check can, before a verdict is used.

It compares each beam's reference distance with the distance the bench's
calibrated geometry predicts for the **declared** object (task inputs:
shape, depth along the free axis, height, width), and fails if they differ
by more than ``TOLERANCE_M``. It uses no simulator state and no evaluator
data: only the bench calibration and the declared task inputs.

Predicted references (the object stands centred at the grasp height):

- side beam (horizontal, along the free axis, ``standoff`` from the grasp
  axis): ``standoff - depth / 2``; ``depth`` is the object's extent along
  the free axis (a cylinder's diameter, a box's side, a diagonal box's
  diagonal, a sphere's diameter);
- bottom beam (vertical, ``offset`` from the grasp axis, starting at
  ``start`` above the floor): to the object's underside at that offset:
  flat-bottomed shapes ``grasp_height - height / 2 - start``; a sphere of
  radius ``r`` ``grasp_height - sqrt(r**2 - offset**2) - start``.

Declared before the targeted validation ran (protocol, section 10.4); the
tolerance covers the placement error (1 mm), the beam pose calibration and
the model's linearity with margin, and is far below the clearance between
any object surface and a foreign body in the beam (an occluder at 60 mm
from the sensor reads 59 mm against 65 mm or more for an object).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import math

BEAM_PATH_CHECK = 'bench-beam-path/1'
TOLERANCE_M = 0.003
FLAT_BOTTOMED = frozenset({'box', 'cylinder'})


@dataclass(frozen=True)
class BeamGeometry:
    """A bench beam's calibrated pose, as the check needs it."""

    name: str  # laser_bottom or laser_side
    standoff_m: float  # side: from the grasp axis; bottom: offset from the grasp axis
    start_height_m: float  # bottom: start above the floor (unused for the side beam)


@dataclass(frozen=True)
class DeclaredObject:
    """The declared task inputs the check uses."""

    shape: str
    depth_m: float  # extent along the free axis
    height_m: float
    width_m: float


def declared_object(inputs: Mapping[str, object]) -> DeclaredObject:
    """Return the check's object from declared task inputs (``{name: {value: ...}}``)."""

    def value(name: str) -> object:
        entry = inputs[name]
        return entry['value'] if isinstance(entry, Mapping) else entry

    return DeclaredObject(
        str(value('shape')),
        float(value('depth_m')),  # type: ignore[arg-type]
        float(value('height_m')),  # type: ignore[arg-type]
        float(value('width_m')),  # type: ignore[arg-type]
    )


def predicted_reference(beam: BeamGeometry, grasp_height_m: float, item: DeclaredObject) -> float:
    """Return the distance ``beam`` should read at rest with ``item`` in place."""
    if beam.name == 'laser_side':
        return beam.standoff_m - item.depth_m / 2.0
    if beam.name != 'laser_bottom':
        raise ValueError(f'unknown beam {beam.name!r}')
    if item.shape in FLAT_BOTTOMED:
        underside = grasp_height_m - item.height_m / 2.0
    elif item.shape == 'sphere':
        radius = item.width_m / 2.0
        if beam.standoff_m >= radius:
            raise ValueError('the bottom beam misses the sphere')
        underside = grasp_height_m - math.sqrt(radius**2 - beam.standoff_m**2)
    else:
        raise ValueError(f'no prediction for shape {item.shape!r}')
    return underside - beam.start_height_m


@dataclass(frozen=True)
class PathCheck:
    """The check's result for one trial."""

    passed: bool
    reasons: tuple[str, ...]
    residuals_m: Mapping[str, float]  # measured minus predicted, per beam

    def to_record(self) -> dict[str, object]:
        """Return a JSON-ready record."""
        return {
            'check': BEAM_PATH_CHECK,
            'passed': self.passed,
            'reasons': list(self.reasons),
            'residuals_m': dict(self.residuals_m),
            'tolerance_m': TOLERANCE_M,
        }


def check(
    references_m: Mapping[str, float | None],
    beams: Mapping[str, BeamGeometry],
    grasp_height_m: float,
    item: DeclaredObject,
) -> PathCheck:
    """
    Check each beam's reference against the declared geometry.

    ``references_m`` maps a beam name to its reference distance (None when
    the criterion took no reference). A missing beam, a missing reference
    or a residual beyond ``TOLERANCE_M`` fails the check.
    """
    reasons: list[str] = []
    residuals: dict[str, float] = {}
    for name, beam in sorted(beams.items()):
        reference = references_m.get(name)
        if reference is None or not math.isfinite(reference):
            reasons.append(f'no_reference:{name}')
            continue
        residual = reference - predicted_reference(beam, grasp_height_m, item)
        residuals[name] = residual
        if abs(residual) > TOLERANCE_M:
            reasons.append(f'path_mismatch:{name}')
    return PathCheck(not reasons, tuple(reasons), residuals)

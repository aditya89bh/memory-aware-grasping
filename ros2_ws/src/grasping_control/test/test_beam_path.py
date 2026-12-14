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

"""The beam-path check predicts each beam's rest reading from declared geometry (05C)."""

from __future__ import annotations

import math

from grasping_control.experimental.outcome import beam_path
from grasping_control.experimental.outcome.beam_path import (
    BeamGeometry,
    check,
    DeclaredObject,
    predicted_reference,
    TOLERANCE_M,
)
import pytest

BEAMS = {
    'laser_bottom': BeamGeometry('laser_bottom', 0.010, 0.020),
    'laser_side': BeamGeometry('laser_side', 0.100, 0.0),
}
GRASP_HEIGHT = 0.147
CYLINDER = DeclaredObject('cylinder', 0.030, 0.060, 0.030)
SPHERE = DeclaredObject('sphere', 0.040, 0.040, 0.040)


def test_flat_bottomed_predictions() -> None:
    # As measured at rest on the compiled scene (test_retention_sensors).
    assert predicted_reference(BEAMS['laser_side'], GRASP_HEIGHT, CYLINDER) == pytest.approx(0.085)
    assert predicted_reference(BEAMS['laser_bottom'], GRASP_HEIGHT, CYLINDER) == pytest.approx(
        0.097
    )


def test_a_sphere_is_seen_on_its_curved_underside() -> None:
    expected = GRASP_HEIGHT - math.sqrt(0.020**2 - 0.010**2) - 0.020
    assert predicted_reference(BEAMS['laser_bottom'], GRASP_HEIGHT, SPHERE) == pytest.approx(
        expected
    )


def test_the_declared_geometry_passes() -> None:
    result = check({'laser_bottom': 0.0971, 'laser_side': 0.0849}, BEAMS, GRASP_HEIGHT, CYLINDER)
    assert result.passed and not result.reasons
    assert abs(result.residuals_m['laser_side']) < TOLERANCE_M


def test_an_occluded_beam_fails() -> None:
    result = check({'laser_bottom': 0.097, 'laser_side': 0.059}, BEAMS, GRASP_HEIGHT, CYLINDER)
    assert not result.passed
    assert result.reasons == ('path_mismatch:laser_side',)


@pytest.mark.parametrize(
    'references', [{'laser_side': 0.085}, {'laser_bottom': 0.097, 'laser_side': None}]
)
def test_a_missing_reference_fails(references: dict[str, float | None]) -> None:
    result = check(references, BEAMS, GRASP_HEIGHT, CYLINDER)
    assert not result.passed
    assert any(reason.startswith('no_reference:') for reason in result.reasons)


def test_unknown_shapes_and_beams_are_refused() -> None:
    with pytest.raises(ValueError, match='no prediction'):
        predicted_reference(
            BEAMS['laser_bottom'], GRASP_HEIGHT, DeclaredObject('torus', 0.03, 0.03, 0.03)
        )
    with pytest.raises(ValueError, match='unknown beam'):
        predicted_reference(BeamGeometry('laser_top', 0.1, 0.0), GRASP_HEIGHT, CYLINDER)


def test_declared_inputs_are_read_with_their_values() -> None:
    inputs = {
        'shape': {'value': 'box', 'source': 'declared'},
        'depth_m': {'value': 0.042426},
        'height_m': {'value': 0.05},
        'width_m': {'value': 0.042426},
    }
    item = beam_path.declared_object(inputs)
    assert item == DeclaredObject('box', 0.042426, 0.05, 0.042426)
    assert beam_path.check({}, BEAMS, GRASP_HEIGHT, item).to_record()['passed'] is False

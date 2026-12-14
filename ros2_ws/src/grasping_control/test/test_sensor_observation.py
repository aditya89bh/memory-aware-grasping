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

"""The independent sensor observation interface (05B C05)."""

from __future__ import annotations

import ast
from dataclasses import replace
import math
from pathlib import Path

from grasping_control.experimental.outcome.observation import (
    fill_message,
    from_message,
    OBSERVATION_SCHEMA,
    ObservationError,
    SensorObservation,
    Validity,
)
from grasping_interfaces.msg import SensorObservation as SensorObservationMsg
import pytest

OUTCOME = Path(__file__).resolve().parents[1] / 'grasping_control' / 'experimental' / 'outcome'


def _valid(**changes: object) -> SensorObservation:
    fields: dict[str, object] = {
        'stamp': 12.5,
        'sensor_id': 'bench/franka_hand/laser_bottom',
        'sequence': 7,
        'quantity': 'distance',
        'unit': 'm',
        'value': 0.0971,
        'uncertainty': 5e-5,
        'validity': Validity.VALID,
        'calibration_version': 'bench-laser-calibration/1',
        'provenance': 'simulated:laser-displacement-model/1',
    }
    fields.update(changes)
    return SensorObservation(**fields)  # type: ignore[arg-type]


def _invalid(validity: Validity) -> SensorObservation:
    return _valid(validity=validity, value=math.nan, uncertainty=math.nan)


def test_a_valid_measurement_has_its_value_uncertainty_and_identity() -> None:
    observation = _valid()
    assert observation.valid and observation.simulated
    assert (observation.quantity, observation.unit) == ('distance', 'm')


@pytest.mark.parametrize('validity', [v for v in Validity if v is not Validity.VALID])
def test_an_invalid_measurement_carries_no_value(validity: Validity) -> None:
    assert not _invalid(validity).valid
    with pytest.raises(ObservationError, match='carries no value'):
        _valid(validity=validity)


@pytest.mark.parametrize(
    ('changes', 'match'),
    [
        ({'value': math.inf}, 'finite value'),
        ({'uncertainty': math.nan}, 'finite value'),
        ({'uncertainty': -1e-5}, 'not be negative'),
        ({'stamp': -1.0}, 'stamp'),
        ({'stamp': math.nan}, 'stamp'),
        ({'sequence': -1}, 'sequence'),
        ({'sensor_id': 'laser_bottom'}, 'sensor_id'),
        ({'sensor_id': 'evaluator/object_odometry/x'}, 'sensor_id'),
        ({'unit': 'mm'}, 'accepted quantity'),
        ({'quantity': 'object_pose'}, 'accepted quantity'),
        ({'provenance': 'evaluator:criterion_v2'}, 'provenance'),
        ({'provenance': 'simulated:'}, 'provenance'),
        ({'calibration_version': ''}, 'uncalibrated'),
    ],
)
def test_the_interface_refuses_what_it_does_not_allow(
    changes: dict[str, object], match: str
) -> None:
    with pytest.raises(ObservationError, match=match):
        _valid(**changes)


def test_an_uncalibrated_measurement_needs_no_calibration_version() -> None:
    observation = _invalid(Validity.UNCALIBRATED)
    assert not replace(observation, calibration_version='').valid


def test_records_round_trip_with_nan_as_null() -> None:
    for observation in (_valid(), _invalid(Validity.NO_RETURN)):
        record = observation.to_record()
        assert record['schema'] == OBSERVATION_SCHEMA
        restored = SensorObservation.from_record(record)
        assert restored.to_record() == record
    assert _invalid(Validity.DROPOUT).to_record()['value'] is None


@pytest.mark.parametrize(
    'broken',
    [{'schema': 'other/1'}, {'stamp': 'now'}, {'validity': 'guess'}, {'value': 'far'}],
)
def test_malformed_records_are_refused(broken: dict[str, object]) -> None:
    with pytest.raises(ObservationError):
        SensorObservation.from_record({**_valid().to_record(), **broken})


def test_messages_round_trip() -> None:
    for observation in (_valid(stamp=1797239195.123456), _invalid(Validity.OUT_OF_RANGE)):
        message = SensorObservationMsg()
        fill_message(observation, message)
        restored = from_message(message)
        expected = observation.to_record()
        assert restored.to_record() == pytest.approx(expected)


def test_a_message_with_an_unknown_validity_is_refused() -> None:
    message = SensorObservationMsg()
    fill_message(_valid(), message)
    message.validity = 'probably'
    with pytest.raises(ObservationError, match='unknown validity'):
        from_message(message)


def _imports(path: Path) -> set[str]:
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
    return names


def test_the_outcome_package_reads_no_simulator_or_evaluator_data() -> None:
    files = sorted(OUTCOME.glob('*.py'))
    assert files
    for path in files:
        text = path.read_text(encoding='utf-8')
        assert '/evaluator' not in text and '/sensor_model' not in text, path
        for name in _imports(path):
            assert not name.startswith(('grasping_simulation', 'mujoco')), (path, name)
            assert not name.startswith('grasping_control.application'), (path, name)

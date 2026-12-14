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
The independent sensor observation, ``independent-sensor-observation/1`` (05B C05).

One measurement of a bench-mounted sensor, as the outcome-confirmation
monitor receives it (ROS 2: ``grasping_interfaces/msg/SensorObservation``):

- ``stamp``: when the quantity was measured, s on the sensor's clock (the
  simulation clock for a simulated sensor), not when it arrived;
- ``sensor_id``: which bench sensor (``bench/<gripper>/<name>``);
- ``sequence``: increasing per sensor, so gaps and reordering are visible;
- ``quantity`` and ``unit``: what was measured, in its SI unit; only the
  pairs in ``QUANTITIES`` are accepted and values are never converted;
- ``value`` and ``uncertainty`` (one standard deviation, same unit): finite
  for a valid measurement and NaN otherwise. An invalid measurement
  carries no value, so it cannot be mistaken for one;
- ``validity``: ``valid``, or why not (``Validity``);
- ``calibration_version``: the calibration the value was computed with;
  a measurement without one is ``uncalibrated``;
- ``provenance``: ``simulated:<sensor model id>`` for a simulated sensor
  (its output only: never simulator state) or ``hardware:<device id>``.

The record does not say what the measurement means for the grasp: that
is the criterion's job (C07).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
import math
import re
from typing import Protocol

OBSERVATION_SCHEMA = 'independent-sensor-observation/1'
# The physical quantities accepted, with their SI unit.
QUANTITIES = {'distance': 'm'}
PROVENANCE_KINDS = ('simulated', 'hardware')
SENSOR_ID = re.compile(r'^bench/[a-z0-9_]+/[a-z0-9_]+$')


class ObservationError(ValueError):
    """An observation that does not satisfy the interface."""


class Validity(Enum):
    """Whether a measurement is valid, and why not."""

    VALID = 'valid'
    NO_RETURN = 'no_return'  # nothing on the measurement path (no surface, lost return)
    OUT_OF_RANGE = 'out_of_range'  # a surface outside the measuring range
    DROPOUT = 'dropout'  # the sensor produced no reading for this sample
    UNCALIBRATED = 'uncalibrated'  # no valid calibration for the reading


@dataclass(frozen=True)
class SensorObservation:
    """One independent sensor measurement (see the module documentation)."""

    stamp: float
    sensor_id: str
    sequence: int
    quantity: str
    unit: str
    value: float
    uncertainty: float
    validity: Validity
    calibration_version: str
    provenance: str

    def __post_init__(self) -> None:
        """Refuse anything the interface does not allow."""
        if not (math.isfinite(self.stamp) and self.stamp >= 0.0):
            raise ObservationError(f'stamp must be finite and not negative, got {self.stamp!r}')
        if not SENSOR_ID.match(self.sensor_id):
            raise ObservationError(f'sensor_id must match {SENSOR_ID.pattern}: {self.sensor_id!r}')
        if self.sequence < 0:
            raise ObservationError('sequence must not be negative')
        if QUANTITIES.get(self.quantity) != self.unit:
            raise ObservationError(
                f'{self.quantity!r} in {self.unit!r} is not an accepted quantity: {QUANTITIES}'
            )
        kind, _, identity = self.provenance.partition(':')
        if kind not in PROVENANCE_KINDS or not identity:
            raise ObservationError(
                f'provenance must be <{"|".join(PROVENANCE_KINDS)}>:<id>, got {self.provenance!r}'
            )
        if not self.calibration_version and self.validity is not Validity.UNCALIBRATED:
            raise ObservationError('a measurement without a calibration is uncalibrated')
        if self.validity is Validity.VALID:
            if not (math.isfinite(self.value) and math.isfinite(self.uncertainty)):
                raise ObservationError('a valid measurement needs a finite value and uncertainty')
            if self.uncertainty < 0.0:
                raise ObservationError('uncertainty must not be negative')
        elif not (math.isnan(self.value) and math.isnan(self.uncertainty)):
            raise ObservationError(f'a {self.validity.value} measurement carries no value')

    @property
    def valid(self) -> bool:
        """Return whether the measurement is valid."""
        return self.validity is Validity.VALID

    @property
    def simulated(self) -> bool:
        """Return whether a sensor model produced the measurement."""
        return self.provenance.startswith('simulated:')

    def to_record(self) -> dict[str, object]:
        """Return the JSON record (NaN as null)."""
        return {
            'schema': OBSERVATION_SCHEMA,
            'stamp': self.stamp,
            'sensor_id': self.sensor_id,
            'sequence': self.sequence,
            'quantity': self.quantity,
            'unit': self.unit,
            'value': self.value if self.valid else None,
            'uncertainty': self.uncertainty if self.valid else None,
            'validity': self.validity.value,
            'calibration_version': self.calibration_version,
            'provenance': self.provenance,
        }

    @classmethod
    def from_record(cls, record: Mapping[str, object]) -> SensorObservation:
        """Return the observation of a JSON record; raise ObservationError if invalid."""
        if record.get('schema') != OBSERVATION_SCHEMA:
            raise ObservationError(f'schema must be {OBSERVATION_SCHEMA!r}')
        try:
            value = _number(record['value'])
            uncertainty = _number(record['uncertainty'])
            return cls(
                stamp=float(record['stamp']),  # type: ignore[arg-type]
                sensor_id=str(record['sensor_id']),
                sequence=int(record['sequence']),  # type: ignore[call-overload]
                quantity=str(record['quantity']),
                unit=str(record['unit']),
                value=value,
                uncertainty=uncertainty,
                validity=Validity(record['validity']),
                calibration_version=str(record['calibration_version']),
                provenance=str(record['provenance']),
            )
        except (KeyError, TypeError, ValueError) as error:
            if isinstance(error, ObservationError):
                raise
            raise ObservationError(f'malformed observation record: {error}') from error


def _number(value: object) -> float:
    """Return a record number; null is NaN (no value)."""
    if value is None:
        return math.nan
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f'not a number: {value!r}')
    return float(value)


class _Time(Protocol):
    sec: int
    nanosec: int


class ObservationMessage(Protocol):
    """The fields of grasping_interfaces/msg/SensorObservation."""

    stamp: _Time
    sensor_id: str
    sequence: int
    quantity: str
    unit: str
    value: float
    uncertainty: float
    validity: str
    calibration_version: str
    provenance: str


def from_message(message: ObservationMessage) -> SensorObservation:
    """Return the observation of a ROS 2 message; raise ObservationError if invalid."""
    try:
        validity = Validity(message.validity)
    except ValueError as error:
        raise ObservationError(f'unknown validity {message.validity!r}') from error
    return SensorObservation(
        stamp=message.stamp.sec + message.stamp.nanosec * 1e-9,
        sensor_id=message.sensor_id,
        sequence=int(message.sequence),
        quantity=message.quantity,
        unit=message.unit,
        value=float(message.value),
        uncertainty=float(message.uncertainty),
        validity=validity,
        calibration_version=message.calibration_version,
        provenance=message.provenance,
    )


def fill_message(observation: SensorObservation, message: ObservationMessage) -> None:
    """Write ``observation`` into a SensorObservation message."""
    seconds = math.floor(observation.stamp)
    message.stamp.sec = seconds
    message.stamp.nanosec = min(round((observation.stamp - seconds) * 1e9), 999_999_999)
    message.sensor_id = observation.sensor_id
    message.sequence = observation.sequence
    message.quantity = observation.quantity
    message.unit = observation.unit
    message.value = observation.value
    message.uncertainty = observation.uncertainty
    message.validity = observation.validity.value
    message.calibration_version = observation.calibration_version
    message.provenance = observation.provenance

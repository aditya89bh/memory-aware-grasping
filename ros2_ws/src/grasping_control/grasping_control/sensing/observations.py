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
Joint-position observations for adaptive sensing (production).

A ``PositionObservation`` is the adapter's ``position`` reading (stock
joint position, validated by the adapter: measured, stale, out of range,
missing or invalid) with everything needed to use it and to trace it:

- the simulation-time stamp of the joint state and its age when read;
- the application's receipt time (monotonic and wall clock);
- the native unit and the **raw** value as the adapter reported it, even
  when it is not current (stale or out of range): never clipped or
  replaced;
- the validity (the adapter's status and reason);
- provenance: gripper, backend, joint, quantity, topic and clock domain,
  and the calibration version used to interpret it.

Only a ``MEASURED`` reading with a stamp is valid input to the detectors.
A stale, out-of-range, missing or invalid reading is kept as an
observation of the *measurement*, not of the gripper: it is never evidence
that the gripper or the object did something.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.adapters.common import ReadingStatus
from grasping_control.application.records import ObservationSnapshot, Stamp
from grasping_control.sensing.calibration import SensingCalibration

QUANTITY = 'position'
PROVENANCE = 'stock joint position (/joint_states), validated by the gripper adapter'


class SensingInputError(ValueError):
    """An observation does not match the sensing calibration."""


@dataclass(frozen=True)
class PositionObservation:
    """One observed joint position with its validity and provenance."""

    gripper_id: str
    backend_id: str
    joint: str
    unit: str
    stamp: float | None  # s, simulation time of the joint state; None if none was received
    age: float | None  # s, the joint state's age when it was read
    received: Stamp  # when the application read it
    status: ReadingStatus  # the adapter's validity
    raw: float | None  # the adapter's value, unchanged (None when there is none)
    reason: str = ''  # why the reading is not measured, or a note
    source: str = '/joint_states'
    clock: str = 'ros'
    quantity: str = QUANTITY
    calibration_version: str = ''
    provenance: str = PROVENANCE

    @property
    def valid(self) -> bool:
        """Return whether this is a current, stamped measurement."""
        return self.status is ReadingStatus.MEASURED and self.stamp is not None

    @property
    def value(self) -> float | None:
        """Return the position if it is valid, else None (the raw value stays in ``raw``)."""
        return self.raw if self.valid else None

    def to_dict(self) -> dict[str, object]:
        """Return a JSON-compatible record of the observation."""
        return {
            'gripper_id': self.gripper_id,
            'backend_id': self.backend_id,
            'joint': self.joint,
            'quantity': self.quantity,
            'unit': self.unit,
            'stamp': self.stamp,
            'age': self.age,
            'received_monotonic': self.received.monotonic,
            'received_wall': self.received.wall,
            'status': self.status.value,
            'raw': self.raw,
            'valid': self.valid,
            'reason': self.reason,
            'source': self.source,
            'clock': self.clock,
            'calibration_version': self.calibration_version,
            'provenance': self.provenance,
        }


def position_observation(
    snapshot: ObservationSnapshot, calibration: SensingCalibration
) -> PositionObservation:
    """
    Return the position observation of ``snapshot``.

    Raise SensingInputError if the snapshot is for another gripper or its
    position is in another unit than the calibration's: a mismatch is a
    configuration error, not a reading.
    """
    observation = snapshot.observation
    if observation.gripper_id != calibration.gripper_id:
        raise SensingInputError(
            f'observation of {observation.gripper_id}, calibration of {calibration.gripper_id}'
        )
    if QUANTITY not in observation.readings:
        raise SensingInputError(f'{observation.gripper_id} reports no {QUANTITY} reading')
    reading = observation[QUANTITY]
    if reading.unit != calibration.unit:
        raise SensingInputError(
            f'{QUANTITY} is in {reading.unit}, the calibration in {calibration.unit}'
        )
    return PositionObservation(
        observation.gripper_id,
        snapshot.backend_id,
        calibration.joint,
        reading.unit,
        observation.stamp,
        observation.age,
        snapshot.received,
        reading.status,
        reading.value,
        reading.reason,
        snapshot.source,
        snapshot.clock,
        QUANTITY,
        calibration.version,
    )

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
What a simulated gripper can be commanded with and what it can observe.

**Internal and replaceable.** A temporary representation for the gripper
adapters; not the final common gripper interface.

A profile (``GripperCapabilities``) describes one gripper with one gateway
backend. For every quantity it states:

- whether it can be **commanded**: natively (a gateway input, with the
  range from ``config/grippers.yaml``), translated (the adapter converts it
  to a native input) or not at all;
- whether it can be **observed** by an application: observable (measured
  and published), estimated (computed from observations with a model that
  can be wrong, for example during contact), unavailable, or evaluator-only
  (exists in the simulation, but only evaluation code may read it).

Values are in the unit given, the gripper's native unit for native
quantities. Quantities that look alike are kept apart: a finger position is
not an aperture, an actuator effort limit is not a grasp force, and a
simulated actuator torque is not a motor current.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from enum import Enum

from grasping_control.limits import Completion, Range


class CapabilityError(ValueError):
    """A capability description contradicts itself."""


class Command(Enum):
    """How a quantity can be commanded."""

    NATIVE = 'native'  # a gateway input in the native unit, range from the limits
    TRANSLATED = 'translated'  # converted by the adapter into a native input
    NONE = 'none'


class Observation(Enum):
    """Whether an application may observe a quantity, and how good it is."""

    OBSERVABLE = 'observable'  # measured and published to applications
    ESTIMATED = 'estimated'  # derived with a model that can be wrong
    UNAVAILABLE = 'unavailable'  # not provided at all
    EVALUATOR_ONLY = 'evaluator_only'  # simulator ground truth, for evaluation code only


# The physical dimension of each unit. Units not listed are rejected.
UNIT_DIMENSIONS = {
    'm': 'length',
    'rad': 'angle',
    'm/s': 'linear speed',
    'rad/s': 'angular speed',
    'N': 'force',
    'N*m': 'torque',
    'A': 'current',
    'bool': 'status',
    'pose': 'pose',
}

# Quantities and the dimensions they may have. The native quantities
# (position, speed, effort) depend on the gripper's joint: a prismatic
# finger or a revolute driver.
QUANTITY_DIMENSIONS = {
    'position': {'length', 'angle'},  # the native joint position
    'speed': {'linear speed', 'angular speed'},  # the native joint speed
    'effort': {'force', 'torque'},  # the actuator's effort limit
    'aperture': {'length'},  # total opening between the fingers
    'aperture_speed': {'linear speed'},
    'grasp_force': {'force'},  # physical force on the grasped object
    'motor_current': {'current'},
    'object_detected': {'status'},
    'object_pose': {'pose'},
}

NATIVE_QUANTITIES = ('position', 'speed', 'effort')


@dataclass(frozen=True)
class Quantity:
    """One quantity of a gripper profile."""

    name: str
    unit: str
    meaning: str  # what the value physically is
    command: Command = Command.NONE
    command_range: Range | None = None  # NATIVE only, in ``unit``
    observation: Observation = Observation.UNAVAILABLE
    source: str | None = None  # where an observed or estimated value comes from

    def __post_init__(self) -> None:
        """Reject contradictory descriptions."""
        where = f'quantity {self.name!r}'
        if self.name not in QUANTITY_DIMENSIONS:
            raise CapabilityError(f'{where}: unknown quantity')
        dimension = UNIT_DIMENSIONS.get(self.unit)
        if dimension is None:
            raise CapabilityError(f'{where}: unknown unit {self.unit!r}')
        if dimension not in QUANTITY_DIMENSIONS[self.name]:
            raise CapabilityError(f'{where}: unit {self.unit!r} is a {dimension}')
        if not self.meaning:
            raise CapabilityError(f'{where}: needs a meaning')
        if (self.command is Command.NATIVE) != (self.command_range is not None):
            raise CapabilityError(
                f'{where}: a range is required for, and only for, native commands'
            )
        if self.command is Command.NATIVE and self.name not in NATIVE_QUANTITIES:
            raise CapabilityError(f'{where}: only {NATIVE_QUANTITIES} are native commands')
        if self.command_range is not None and self.command_range.unit != self.unit:
            raise CapabilityError(
                f'{where}: range unit {self.command_range.unit!r} is not {self.unit!r}'
            )
        observed = self.observation in (Observation.OBSERVABLE, Observation.ESTIMATED)
        if observed != (self.source is not None):
            raise CapabilityError(
                f'{where}: a source is required for, and only for, observed or estimated values'
            )

    @property
    def commandable(self) -> bool:
        """Return whether an application can command this quantity."""
        return self.command is not Command.NONE

    @property
    def observable_by_application(self) -> bool:
        """Return whether an application may read a value (measured or estimated)."""
        return self.observation in (Observation.OBSERVABLE, Observation.ESTIMATED)


@dataclass(frozen=True)
class GripperCapabilities:
    """Capabilities of one gripper (``gripper_id``) with one backend."""

    gripper_id: str
    backend_id: str
    joint: str  # the native, commanded joint
    quantities: Mapping[str, Quantity]
    completion: Completion | None = None  # when a position command counts as finished
    notes: tuple[str, ...] = field(default=())

    def __post_init__(self) -> None:
        """Require every known quantity to be described, under its own name."""
        for name, quantity in self.quantities.items():
            if name != quantity.name:
                raise CapabilityError(f'{self.gripper_id}: {name!r} describes {quantity.name!r}')
        missing = set(QUANTITY_DIMENSIONS) - set(self.quantities)
        if missing:
            raise CapabilityError(f'{self.gripper_id}: undescribed quantities {sorted(missing)}')
        position = self.quantities['position']
        if position.command is not Command.NATIVE:
            raise CapabilityError(f'{self.gripper_id}: position must be a native command')
        # Speed and effort are in the units of the native joint.
        angular = position.unit == 'rad'
        expected = {'speed': 'rad/s' if angular else 'm/s', 'effort': 'N*m' if angular else 'N'}
        for name, unit in expected.items():
            if self.quantities[name].unit != unit:
                raise CapabilityError(
                    f'{self.gripper_id}: {name} must be in {unit} for a joint in {position.unit}'
                )

    def __getitem__(self, name: str) -> Quantity:
        """Return the quantity ``name``; KeyError if unknown."""
        return self.quantities[name]

    @property
    def native_units(self) -> dict[str, str]:
        """Return the unit of each native command quantity."""
        return {name: self.quantities[name].unit for name in NATIVE_QUANTITIES}

    @property
    def operating_limits(self) -> dict[str, Range]:
        """Return the range of every native command this backend accepts."""
        return {
            name: quantity.command_range
            for name, quantity in self.quantities.items()
            if quantity.command_range is not None
        }

    def commandable(self) -> list[str]:
        """Return the quantities that can be commanded, natively or translated."""
        return [name for name, quantity in self.quantities.items() if quantity.commandable]

    def with_observation(self, *observations: Observation) -> list[str]:
        """Return the quantities with one of the given observation kinds."""
        return [
            name
            for name, quantity in self.quantities.items()
            if quantity.observation in observations
        ]

    def unsupported_commands(self, requested: Iterable[str]) -> list[str]:
        """Return the requested quantities this profile cannot command."""
        return [
            name
            for name in requested
            if name not in self.quantities or not self.quantities[name].commandable
        ]

    def unavailable_observations(self, requested: Iterable[str]) -> list[str]:
        """Return the requested quantities an application cannot observe."""
        return [
            name
            for name in requested
            if name not in self.quantities or not self.quantities[name].observable_by_application
        ]

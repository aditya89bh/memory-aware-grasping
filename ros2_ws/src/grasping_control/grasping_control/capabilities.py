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
from pathlib import Path

from grasping_control.limits import Completion, GripperLimits, load_limits, Range
import yaml


class CapabilityError(ValueError):
    """A capability description contradicts itself or the command limits."""


class UnknownProfileError(LookupError):
    """No profile exists for the requested gripper and backend."""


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

# What a native speed or effort physically is, and its unit. Speed limits
# the reference ramp (not a measured velocity); effort limits a simulated
# actuator (not a force on an object). Incompatible semantics are never
# compared or exchanged.
NATIVE_SEMANTICS = {
    'finger_reference_speed': 'm/s',  # Franka: one finger's reference rate
    'driver_reference_speed': 'rad/s',  # Robotiq: the driver angle's reference rate
    'actuator_tendon_force_limit': 'N',  # Franka: tendon force shared by both fingers
    'driver_torque_limit': 'N*m',  # Robotiq: actuator torque on the driver tendon
}
SEMANTIC_QUANTITIES = ('speed', 'effort')

# Application operations (docs/architecture/0004; the values of
# grasping_control.application.records.Operation).
KNOWN_OPERATIONS = ('open', 'move', 'grasp', 'release', 'hold', 'stop')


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
    semantic: str | None = None  # speed and effort: a key of NATIVE_SEMANTICS

    def __post_init__(self) -> None:
        """Reject contradictory descriptions."""
        where = f'quantity {self.name!r}'
        if self.semantic is not None and self.name not in SEMANTIC_QUANTITIES:
            raise CapabilityError(f'{where}: only {SEMANTIC_QUANTITIES} have a semantic')
        if self.semantic is not None:
            if self.semantic not in NATIVE_SEMANTICS:
                raise CapabilityError(f'{where}: unknown semantic {self.semantic!r}')
            if NATIVE_SEMANTICS[self.semantic] != self.unit:
                raise CapabilityError(
                    f'{where}: {self.semantic} is in {NATIVE_SEMANTICS[self.semantic]}, '
                    f'not {self.unit}'
                )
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
    # Application operations this backend supports, and why the others are not.
    operations: tuple[str, ...] = ()
    unsupported_operations: Mapping[str, str] = field(default_factory=dict)
    restrictions: tuple[str, ...] = ()  # backend-specific limitations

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
        where = f'{self.gripper_id}/{self.backend_id}'
        unknown = (set(self.operations) | set(self.unsupported_operations)) - set(KNOWN_OPERATIONS)
        if unknown:
            raise CapabilityError(f'{where}: unknown operations {sorted(unknown)}')
        both = set(self.operations) & set(self.unsupported_operations)
        if both:
            raise CapabilityError(f'{where}: {sorted(both)} both supported and unsupported')
        if self.operations or self.unsupported_operations:
            missing = (
                set(KNOWN_OPERATIONS) - set(self.operations) - set(self.unsupported_operations)
            )
            if missing:
                raise CapabilityError(f'{where}: operations {sorted(missing)} are not described')
        if any(not reason for reason in self.unsupported_operations.values()):
            raise CapabilityError(f'{where}: an unsupported operation needs a reason')

    def supports(self, operation: str) -> bool:
        """Return whether the application operation is supported."""
        return operation in self.operations

    def unsupported_reason(self, operation: str) -> str:
        """Return why ``operation`` is unsupported ('' if it is supported)."""
        if operation in self.operations:
            return ''
        if operation not in KNOWN_OPERATIONS:
            return f'unknown operation {operation!r}'
        return self.unsupported_operations.get(operation, 'not described for this backend')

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


# The gateway's backends (grasping_control.gateway.BACKENDS).
KNOWN_BACKENDS = ('trajectory', 'parallel_gripper')

_QUANTITY_KEYS = {'unit', 'meaning', 'command', 'translates', 'observation', 'source', 'semantic'}
_BACKEND_KEYS = {'native', 'operations', 'restrictions'}


def default_capabilities_path() -> Path:
    """Return the installed config/capabilities.yaml."""
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory('grasping_control'))
    return share / 'config' / 'capabilities.yaml'


@dataclass(frozen=True)
class CapabilityCatalog:
    """The profiles of every gripper and backend, as loaded and validated."""

    profiles: Mapping[tuple[str, str], GripperCapabilities]

    def grippers(self) -> list[str]:
        """Return the described grippers."""
        return sorted({gripper for gripper, _ in self.profiles})

    def backends(self, gripper: str) -> list[str]:
        """Return the backends described for ``gripper``."""
        return sorted(backend for name, backend in self.profiles if name == gripper)

    def get(self, gripper: str, backend: str) -> GripperCapabilities:
        """Return the profile of ``gripper`` with ``backend``; UnknownProfileError if none."""
        try:
            return self.profiles[(gripper, backend)]
        except KeyError:
            known = ', '.join(f'{g}/{b}' for g, b in sorted(self.profiles))
            raise UnknownProfileError(
                f'no capability profile for {gripper}/{backend}; known: {known}'
            ) from None


def _text(entry: Mapping[str, object], key: str, where: str) -> str:
    value = entry.get(key)
    if not isinstance(value, str) or not value:
        raise CapabilityError(f'{where}.{key}: needs a non-empty string')
    return value


def _enum[E: Enum](kind: type[E], entry: Mapping[str, object], key: str, where: str) -> E:
    value = entry.get(key)
    try:
        return kind(value)
    except ValueError:
        choices = [member.value for member in kind]
        raise CapabilityError(f'{where}.{key}: {value!r} is not one of {choices}') from None


def _native_range(name: str, limits: GripperLimits, unit: str, where: str) -> Range:
    allowed = {'position': limits.position, 'speed': limits.speed, 'effort': limits.effort}[name]
    if allowed is None:
        raise CapabilityError(f'{where}: native command, but grippers.yaml does not support it')
    if allowed.unit != unit:
        raise CapabilityError(f'{where}: unit {unit!r}, but grippers.yaml uses {allowed.unit!r}')
    return allowed


def _native_commands(backends: object, gripper: str) -> dict[str, set[str]]:
    if not isinstance(backends, dict) or not backends:
        raise CapabilityError(f'{gripper}.backends: needs at least one backend')
    natives = {}
    for backend, entry in backends.items():
        where = f'{gripper}.backends.{backend}'
        if backend not in KNOWN_BACKENDS:
            raise CapabilityError(f'{where}: unknown backend; known: {list(KNOWN_BACKENDS)}')
        if isinstance(entry, dict) and set(entry) - _BACKEND_KEYS:
            raise CapabilityError(f'{where}: unknown keys {sorted(set(entry) - _BACKEND_KEYS)}')
        listed = entry.get('native') if isinstance(entry, dict) else None
        if not isinstance(listed, list) or not all(isinstance(n, str) for n in listed):
            raise CapabilityError(f'{where}.native: needs a list of quantities')
        if len(set(listed)) != len(listed):
            raise CapabilityError(f'{where}.native: lists a quantity twice')
        unknown = set(listed) - set(NATIVE_QUANTITIES)
        if unknown:
            raise CapabilityError(f'{where}.native: {sorted(unknown)} are not native quantities')
        natives[backend] = set(listed)
    return natives


def _quantity(
    name: str, entry: object, natives: set[str], limits: GripperLimits, where: str
) -> Quantity:
    if name not in QUANTITY_DIMENSIONS:
        raise CapabilityError(f'{where}: unknown quantity')
    if not isinstance(entry, dict):
        raise CapabilityError(f'{where}: expected a mapping')
    unknown = set(entry) - _QUANTITY_KEYS
    if unknown:
        raise CapabilityError(f'{where}: unknown keys {sorted(unknown)}')
    unit = _text(entry, 'unit', where)
    if unit not in UNIT_DIMENSIONS:
        raise CapabilityError(f'{where}: unknown unit {unit!r}')
    command = _enum(Command, entry, 'command', where)
    observation = _enum(Observation, entry, 'observation', where)
    source = entry.get('source')
    if source is not None and not isinstance(source, str):
        raise CapabilityError(f'{where}.source: needs a string')
    translates = entry.get('translates')
    if (command is Command.TRANSLATED) != (translates is not None):
        raise CapabilityError(f'{where}: "translates" is required for, and only for, translated')
    if command is Command.NATIVE and name not in NATIVE_QUANTITIES:
        raise CapabilityError(f'{where}: only {NATIVE_QUANTITIES} are native commands')
    if name in natives and command is not Command.NATIVE:
        raise CapabilityError(f'{where}: a backend lists it as native, but command is {command}')
    command_range = None
    if command is Command.NATIVE:
        # Checked even where no backend accepts it, so that the units agree.
        allowed = _native_range(name, limits, unit, where)
        if name in natives:
            command_range = allowed
        else:
            command = Command.NONE
    elif command is Command.TRANSLATED:
        if translates not in NATIVE_QUANTITIES:
            raise CapabilityError(f'{where}.translates: {translates!r} is not a native quantity')
        if translates not in natives:
            command = Command.NONE  # this backend cannot execute the native input
    meaning = _text(entry, 'meaning', where)
    semantic = entry.get('semantic')
    if name in SEMANTIC_QUANTITIES and not isinstance(semantic, str):
        raise CapabilityError(f'{where}.semantic: needs the native quantity it limits')
    return Quantity(name, unit, meaning, command, command_range, observation, source, semantic)


def _strings(value: object, where: str) -> tuple[str, ...]:
    if value is None:
        return ()
    if not isinstance(value, list) or not all(isinstance(v, str) and v for v in value):
        raise CapabilityError(f'{where}: needs a list of strings')
    if len(set(value)) != len(value):
        raise CapabilityError(f'{where}: lists an entry twice')
    return tuple(value)


def _unsupported(value: object, where: str) -> dict[str, str]:
    if value is None:
        return {}
    if not isinstance(value, dict) or not all(
        isinstance(k, str) and isinstance(v, str) for k, v in value.items()
    ):
        raise CapabilityError(f'{where}: needs a mapping from operation to reason')
    return dict(value)


def parse_capabilities(data: object, limits: Mapping[str, GripperLimits]) -> CapabilityCatalog:
    """
    Parse and validate capability profiles against the command limits.

    Raises CapabilityError for an invalid or contradictory configuration:
    unknown quantities, units, backends or keys; a unit that does not fit
    the quantity or differs from grippers.yaml; a native command that the
    limits do not support; an evaluator-only quantity that can be
    commanded; an observed value without a source.
    """
    if not isinstance(data, dict) or not isinstance(data.get('profiles'), dict):
        raise CapabilityError('expected a mapping with key "profiles"')
    profiles: dict[tuple[str, str], GripperCapabilities] = {}
    for gripper, entry in data['profiles'].items():
        if gripper not in limits:
            raise CapabilityError(f'{gripper}: no command limits in grippers.yaml')
        if not isinstance(entry, dict):
            raise CapabilityError(f'{gripper}: expected a mapping')
        gripper_limits = limits[gripper]
        joint = _text(entry, 'joint', gripper)
        if joint != gripper_limits.joint:
            raise CapabilityError(
                f'{gripper}.joint: {joint!r}, but grippers.yaml uses {gripper_limits.joint!r}'
            )
        quantities = entry.get('quantities')
        if not isinstance(quantities, dict):
            raise CapabilityError(f'{gripper}.quantities: expected a mapping')
        unsupported = _unsupported(
            entry.get('unsupported_operations'), f'{gripper}.unsupported_operations'
        )
        for backend, natives in _native_commands(entry.get('backends'), gripper).items():
            built = {
                name: _quantity(
                    name, described, natives, gripper_limits, f'{gripper}.quantities.{name}'
                )
                for name, described in quantities.items()
            }
            described = entry['backends'][backend]
            where = f'{gripper}.backends.{backend}'
            operations = _strings(described.get('operations'), f'{where}.operations')
            profiles[(gripper, backend)] = GripperCapabilities(
                gripper,
                backend,
                joint,
                built,
                gripper_limits.completion,
                operations=operations,
                unsupported_operations={
                    operation: reason
                    for operation, reason in unsupported.items()
                    if operation not in operations
                },
                restrictions=_strings(described.get('restrictions'), f'{where}.restrictions'),
            )
    return CapabilityCatalog(profiles)


def load_capabilities(
    path: Path | None = None, limits: Mapping[str, GripperLimits] | None = None
) -> CapabilityCatalog:
    """Load profiles (default: installed) checked against limits (default: installed)."""
    with (path or default_capabilities_path()).open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    return parse_capabilities(data, load_limits() if limits is None else limits)

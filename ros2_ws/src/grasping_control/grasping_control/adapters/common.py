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
Types and behaviour shared by the gripper adapters (not an interface).

Observations are explicit about what is known. A ``Reading`` is measured,
estimated, stale (the last value, too old to trust), out of range (a raw
value outside what the joint can physically reach), missing, invalid or
unavailable; only measured and estimated readings are current values.
Placeholders are never values: a NaN velocity or effort in
``/joint_states`` means "not measured", and an unavailable quantity has no
value at all, never zero.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum
import math

from grasping_control.capabilities import CapabilityCatalog, GripperCapabilities, Observation
from grasping_control.limits import GripperLimits, Range, validate
from grasping_control.readiness import ReadinessLimits
from grasping_control.validation import ValidationError

# Joint states older than this are stale: the gateway's readiness limit.
DEFAULT_MAX_AGE = ReadinessLimits().joint_state_timeout  # s
# Clock skew tolerated before a stamp counts as being in the future. With
# simulation time, /clock and /joint_states are separate topics, and a node's
# clock was seen 2 ms (a simulation step) behind the joint state it had just
# received; 10 ms allows a few steps of that lag.
FUTURE_TOLERANCE = 0.01  # s


class AdapterError(ValueError):
    """A request cannot be translated for this gripper."""


class CommandRejectedError(AdapterError):
    """A translated command violates the profile: unsupported or out of range."""

    def __init__(self, errors: tuple[ValidationError, ...]) -> None:
        """Keep the validation errors."""
        super().__init__('; '.join(f'{e.field}: {e.code.value}: {e.message}' for e in errors))
        self.errors = errors


@dataclass(frozen=True)
class NativeCommand:
    """A gateway command in the gripper's native joint units."""

    joint: str
    position: float
    speed: float | None = None  # None: the gateway applies its default
    effort: float | None = None  # None: the gateway applies its default


class ReadingStatus(Enum):
    """What a reading's value is worth."""

    MEASURED = 'measured'
    ESTIMATED = 'estimated'  # computed with a model that can be wrong
    STALE = 'stale'  # the last value, older than the allowed age
    # A finite value beyond the joint's range by more than the adapter's
    # stop tolerance: kept unchanged (never clipped), but not physically
    # meaningful, so not a current value.
    OUT_OF_RANGE = 'out_of_range'
    MISSING = 'missing'  # expected, but not received
    INVALID = 'invalid'  # received, but not a usable value
    UNAVAILABLE = 'unavailable'  # this gripper or simulation does not provide it


_WITH_VALUE = (
    ReadingStatus.MEASURED,
    ReadingStatus.ESTIMATED,
    ReadingStatus.STALE,
    ReadingStatus.OUT_OF_RANGE,
)


@dataclass(frozen=True)
class Reading:
    """One observed quantity: a value only when there is one."""

    status: ReadingStatus
    unit: str
    value: float | None = None
    reason: str = ''

    def __post_init__(self) -> None:
        """Require a value exactly when there is one, and a reason when it is not current."""
        if self.status in _WITH_VALUE:
            if self.value is None or not math.isfinite(self.value):
                raise ValueError(f'a {self.status.value} reading needs a finite value')
        elif self.value is not None:
            raise ValueError(f'a {self.status.value} reading has no value')
        if (
            self.status not in (ReadingStatus.MEASURED, ReadingStatus.ESTIMATED)
            and not self.reason
        ):
            raise ValueError(f'a {self.status.value} reading needs a reason')

    @property
    def current(self) -> bool:
        """Return whether the value is a current measurement or estimate."""
        return self.status in (ReadingStatus.MEASURED, ReadingStatus.ESTIMATED)


@dataclass(frozen=True)
class JointSample:
    """A /joint_states message, independent of ROS 2 types."""

    stamp: float  # s, the header stamp (simulation time)
    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...] = ()
    efforts: tuple[float, ...] = ()

    @classmethod
    def from_message(cls, message: object) -> JointSample:
        """Convert a sensor_msgs/JointState (any object with its fields)."""
        stamp = message.header.stamp  # type: ignore[attr-defined]
        return cls(
            stamp.sec + stamp.nanosec * 1e-9,
            tuple(message.name),  # type: ignore[attr-defined]
            tuple(float(v) for v in message.position),  # type: ignore[attr-defined]
            tuple(float(v) for v in message.velocity),  # type: ignore[attr-defined]
            tuple(float(v) for v in message.effort),  # type: ignore[attr-defined]
        )

    def position(self, joint: str) -> float | None:
        """Return the joint's position as sent (possibly NaN); None if absent."""
        return _entry(self.names, self.positions, joint)


def _entry(names: Sequence[str], values: Sequence[float], joint: str) -> float | None:
    if joint not in names:
        return None
    index = names.index(joint)
    return values[index] if index < len(values) else None


@dataclass(frozen=True)
class GripperObservation:
    """The readings of every quantity of a gripper profile at one time."""

    gripper_id: str
    stamp: float | None  # s, of the joint state used; None if none
    age: float | None  # s, at the time of the observation
    readings: Mapping[str, Reading] = field(default_factory=dict)

    def __getitem__(self, quantity: str) -> Reading:
        """Return the reading of ``quantity``."""
        return self.readings[quantity]


@dataclass(frozen=True)
class SampleState:
    """Whether a joint state can be used, and why not."""

    status: ReadingStatus  # MEASURED (fresh), STALE, MISSING or INVALID
    reason: str = ''
    age: float | None = None


_NOT_OBSERVED = {
    Observation.UNAVAILABLE: 'not provided by the simulated gripper',
    Observation.EVALUATOR_ONLY: 'simulator ground truth, for evaluation code only',
}


class GripperAdapter:
    """Shared part of an adapter: its profile and the freshness of observations."""

    GRIPPER_ID = ''
    # How far, in the native position unit, a measured joint may lie beyond
    # the profile's position range and still be a joint resting against its
    # mechanical stop. Beyond it a reading is OUT_OF_RANGE. Set per gripper
    # from measurements (docs/architecture/adaptive-sensing-foundation-results.md).
    POSITION_STOP_TOLERANCE = 0.0

    def __init__(
        self, capabilities: GripperCapabilities, max_age: float = DEFAULT_MAX_AGE
    ) -> None:
        """Bind the adapter to a capability profile of its gripper."""
        if capabilities.gripper_id != self.GRIPPER_ID:
            raise AdapterError(
                f'{type(self).__name__} needs a {self.GRIPPER_ID} profile, '
                f'got {capabilities.gripper_id}'
            )
        if not (math.isfinite(max_age) and max_age > 0.0):
            raise AdapterError(f'max_age must be finite and positive, got {max_age}')
        self.capabilities = capabilities
        self.max_age = max_age

    @classmethod
    def from_catalog(
        cls, catalog: CapabilityCatalog, backend: str, **options: object
    ) -> GripperAdapter:
        """Return the adapter for ``backend``, with the discovered profile."""
        # Options are those of the concrete adapter's constructor.
        return cls(catalog.get(cls.GRIPPER_ID, backend), **options)  # type: ignore[arg-type]

    @property
    def limits(self) -> GripperLimits:
        """Return the command limits of this profile (None where the backend has no input)."""
        ranges = self.capabilities.operating_limits
        return GripperLimits(
            self.capabilities.gripper_id,
            self.joint,
            ranges['position'],
            ranges.get('speed'),
            ranges.get('effort'),
            self.capabilities.completion,
        )

    def native_command(
        self, aperture: float, speed: float | None = None, effort: float | None = None
    ) -> NativeCommand:
        """
        Return the checked native command for an aperture (m) and native speed and effort.

        Speed and effort are the gripper's own native values, passed
        unchanged; only the aperture is translated. Each adapter implements
        the translation; raise AdapterError where it has none.
        """
        raise AdapterError(f'{type(self).__name__} has no aperture translation')

    def translated_limits(self) -> dict[str, Range]:
        """Return the ranges of translated application quantities (e.g. aperture)."""
        return {}

    def checked(self, command: NativeCommand) -> NativeCommand:
        """
        Return ``command`` if the profile allows it; raise CommandRejectedError otherwise.

        The gateway's own validation (grasping_control.limits.validate) with
        the profile's ranges: inputs the backend does not take are
        UNSUPPORTED, values outside a range OUT_OF_RANGE, non-finite values
        NOT_FINITE. Nothing is clipped.
        """
        result = validate(
            self.limits,
            [command.position],
            [] if command.speed is None else [command.speed],
            [] if command.effort is None else [command.effort],
            [command.joint],
        )
        if not result.accepted:
            raise CommandRejectedError(result.errors)
        return command

    @property
    def joint(self) -> str:
        """Return the native, commanded joint."""
        return self.capabilities.joint

    @property
    def backend(self) -> str:
        """Return the gateway backend the profile describes."""
        return self.capabilities.backend_id

    def observe(self, sample: JointSample | None, now: float) -> GripperObservation:
        """
        Return the readings of every quantity of the profile.

        ``sample`` is the latest joint state (None if none was received) and
        ``now`` the current time on the same clock as its stamp. Quantities
        the profile does not make observable are unavailable, whatever the
        message contains.
        """
        state = self.sample_state(sample, now)
        readings: dict[str, Reading] = {}
        for name, quantity in self.capabilities.quantities.items():
            if not quantity.observable_by_application:
                reason = _NOT_OBSERVED[quantity.observation]
                readings[name] = Reading(ReadingStatus.UNAVAILABLE, quantity.unit, reason=reason)
        readings.update(self._observed(sample, state))
        missing = set(self.capabilities.quantities) - set(readings)
        if missing:
            raise AdapterError(f'{type(self).__name__} gave no reading for {sorted(missing)}')
        stamp = None if sample is None else sample.stamp
        return GripperObservation(self.GRIPPER_ID, stamp, state.age, readings)

    def sample_state(self, sample: JointSample | None, now: float) -> SampleState:
        """Return whether ``sample`` is fresh at ``now``, stale, missing or invalid."""
        if sample is None:
            return SampleState(ReadingStatus.MISSING, 'no joint state received')
        if not (math.isfinite(sample.stamp) and math.isfinite(now)):
            return SampleState(ReadingStatus.INVALID, 'the joint state stamp is not finite')
        age = now - sample.stamp
        if age < -FUTURE_TOLERANCE:
            return SampleState(
                ReadingStatus.INVALID, f'the joint state is stamped {-age:.3f} s ahead', age
            )
        if age > self.max_age:
            return SampleState(
                ReadingStatus.STALE,
                f'the joint state is {age:.3f} s old (> {self.max_age} s)',
                age,
            )
        return SampleState(ReadingStatus.MEASURED, age=max(age, 0.0))

    def joint_reading(
        self, sample: JointSample | None, state: SampleState, joint: str, unit: str
    ) -> Reading:
        """Return the measured position of ``joint``, or why there is none."""
        if sample is None or state.status in (ReadingStatus.MISSING, ReadingStatus.INVALID):
            return Reading(state.status, unit, reason=state.reason)
        position = sample.position(joint)
        if position is None:
            return Reading(
                ReadingStatus.MISSING, unit, reason=f'{joint} is not in the joint state'
            )
        if not math.isfinite(position):
            return Reading(ReadingStatus.INVALID, unit, reason=f'{joint} position is {position}')
        beyond = self.beyond_range(position)
        if beyond > self.POSITION_STOP_TOLERANCE:
            reason = (
                f'{joint} position {position:.6g} {unit} is {beyond:.6g} {unit} beyond the '
                f'joint range (stop tolerance {self.POSITION_STOP_TOLERANCE} {unit})'
            )
            return Reading(ReadingStatus.OUT_OF_RANGE, unit, position, _join(state.reason, reason))
        if beyond > 0.0:
            note = f'{joint} at its mechanical stop, {beyond:.3g} {unit} beyond the joint range'
            return Reading(state.status, unit, position, _join(state.reason, note))
        return Reading(state.status, unit, position, state.reason)

    def beyond_range(self, position: float) -> float:
        """Return how far ``position`` lies outside the profile's position range (0 inside)."""
        limits = self.limits.position
        return max(limits.low - position, position - limits.high, 0.0)

    def _observed(self, sample: JointSample | None, state: SampleState) -> dict[str, Reading]:
        """Return the readings of the observable and estimated quantities."""
        raise NotImplementedError


def _join(*reasons: str) -> str:
    return '; '.join(reason for reason in reasons if reason)

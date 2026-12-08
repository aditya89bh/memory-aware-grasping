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
Structural and numerical validation of gripper commands.

A command arrives in the shape of ``control_msgs/action/ParallelGripperCommand``
(a ``sensor_msgs/JointState`` with ``name``, ``position``, ``velocity`` and
``effort`` sequences), always in the gripper's native joint units. Validation
never clips or repairs a value: a command is either accepted unchanged or
rejected with every error found, each with a machine-readable code.

Rules:

- ``position``: exactly one value (the target of the actuated joint).
- ``velocity`` (speed limit) and ``effort`` (effort limit): zero or one value;
  a value is accepted only if the gripper supports that input.
- ``name``: empty, or exactly the gripper's actuated joint.
- every value is a real, finite number (no NaN, no +/-inf, no bool).

Range checks against gripper-specific limits are a separate step
(grasping_control.limits).
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from enum import Enum
import math
from numbers import Real


class ErrorCode(Enum):
    """Why a command was rejected."""

    MALFORMED = 'malformed'  # wrong type or structure
    MISSING = 'missing'  # a required value is absent
    WRONG_DIMENSION = 'wrong_dimension'  # more values than the gripper has joints
    NOT_A_NUMBER = 'not_a_number'  # not a real number
    NOT_FINITE = 'not_finite'  # NaN or infinite
    UNSUPPORTED = 'unsupported'  # an input the gripper does not support
    UNKNOWN_JOINT = 'unknown_joint'  # a joint name that is not the gripper's
    OUT_OF_RANGE = 'out_of_range'  # outside the gripper's configured limits


@dataclass(frozen=True)
class ValidationError:
    """One reason for rejecting a command."""

    code: ErrorCode
    field: str
    message: str

    def __str__(self) -> str:
        """Return ``field: message (code)``."""
        return f'{self.field}: {self.message} ({self.code.value})'


@dataclass(frozen=True)
class GripperCommand:
    """A structurally valid command in native units; None means 'not given'."""

    position: float
    speed: float | None = None
    effort: float | None = None


@dataclass(frozen=True)
class CommandInterface:
    """What a gripper accepts: its actuated joint and optional inputs."""

    joint: str
    supports_speed: bool = False
    supports_effort: bool = False


@dataclass(frozen=True)
class ValidationResult:
    """The validated command, or the errors that reject it."""

    command: GripperCommand | None
    errors: tuple[ValidationError, ...] = field(default_factory=tuple)

    @property
    def accepted(self) -> bool:
        """Return whether the command passed validation."""
        return self.command is not None and not self.errors


def _number(value: object, name: str, errors: list[ValidationError]) -> float | None:
    """Return ``value`` as a finite float, or record why it is not one."""
    if isinstance(value, bool) or not isinstance(value, Real):
        errors.append(
            ValidationError(
                ErrorCode.NOT_A_NUMBER, name, f'expected a real number, got {type(value).__name__}'
            )
        )
        return None
    number = float(value)
    if not math.isfinite(number):
        errors.append(ValidationError(ErrorCode.NOT_FINITE, name, f'{number} is not finite'))
        return None
    return number


def _single(
    values: object, name: str, required: bool, errors: list[ValidationError]
) -> float | None:
    """Validate a sequence that must hold one value (or none, if optional)."""
    if isinstance(values, (str, bytes, bytearray)):
        errors.append(ValidationError(ErrorCode.MALFORMED, name, 'expected a sequence'))
        return None
    items: list[object]
    if isinstance(values, Iterable):
        items = list(values)
    else:
        errors.append(ValidationError(ErrorCode.MALFORMED, name, 'expected a sequence'))
        return None
    if len(items) == 0:
        if required:
            errors.append(ValidationError(ErrorCode.MISSING, name, 'one value is required'))
        return None
    if len(items) > 1:
        errors.append(
            ValidationError(ErrorCode.WRONG_DIMENSION, name, f'expected 1 value, got {len(items)}')
        )
        return None
    return _number(items[0], name, errors)


def validate_command(
    interface: CommandInterface,
    position: object,
    velocity: object = (),
    effort: object = (),
    name: object = (),
) -> ValidationResult:
    """
    Validate a command given as ParallelGripperCommand sequences.

    Return the command unchanged if it is valid; otherwise return all errors.
    """
    errors: list[ValidationError] = []
    names = list(name) if isinstance(name, Sequence) and not isinstance(name, str) else None
    if names is None:
        errors.append(ValidationError(ErrorCode.MALFORMED, 'name', 'expected a sequence'))
    elif names and names != [interface.joint]:
        errors.append(
            ValidationError(
                ErrorCode.UNKNOWN_JOINT,
                'name',
                f'expected [] or [{interface.joint!r}], got {names!r}',
            )
        )
    target = _single(position, 'position', True, errors)
    speed = _single(velocity, 'velocity', False, errors)
    limit = _single(effort, 'effort', False, errors)
    if speed is not None and not interface.supports_speed:
        errors.append(
            ValidationError(ErrorCode.UNSUPPORTED, 'velocity', 'speed limits are not supported')
        )
    if limit is not None and not interface.supports_effort:
        errors.append(
            ValidationError(ErrorCode.UNSUPPORTED, 'effort', 'effort limits are not supported')
        )
    if errors or target is None:
        return ValidationResult(None, tuple(errors))
    return ValidationResult(GripperCommand(target, speed, limit))

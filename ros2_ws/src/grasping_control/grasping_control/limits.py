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
Gripper-specific command limits, loaded from configuration.

Each gripper has a position range and, optionally, speed and effort ranges,
all in the gripper's native joint units (config/grippers.yaml). Values
outside a range are rejected with ``ErrorCode.OUT_OF_RANGE``; nothing is
clipped. Bounds are inclusive.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

from grasping_control.validation import (
    CommandInterface,
    ErrorCode,
    GripperCommand,
    validate_command,
    ValidationError,
    ValidationResult,
)
import yaml


class ConfigurationError(ValueError):
    """The limits configuration is invalid."""


@dataclass(frozen=True)
class Range:
    """An inclusive range of a command input, in ``unit``."""

    low: float
    high: float
    unit: str
    default: float | None = None  # used when a command does not give the input

    def contains(self, value: float) -> bool:
        """Return whether ``value`` lies in the range, bounds included."""
        return self.low <= value <= self.high

    def __str__(self) -> str:
        """Return ``[min, max] unit`` (the default is not shown)."""
        return f'[{self.low}, {self.high}] {self.unit}'


@dataclass(frozen=True)
class Completion:
    """
    When an executed position command counts as finished (trajectory backend).

    Reached: within ``goal_tolerance`` of the target. Stalled: moved less
    than ``stall_velocity_threshold`` x ``stall_timeout`` during the last
    ``stall_timeout`` seconds without reaching the target. Same semantics
    as parallel_gripper_controller's goal_tolerance and stall parameters.
    """

    goal_tolerance: float
    stall_velocity_threshold: float
    stall_timeout: float  # s, simulation time


@dataclass(frozen=True)
class GripperLimits:
    """Limits of one gripper; speed/effort are None when unsupported."""

    name: str
    joint: str
    position: Range
    speed: Range | None = None
    effort: Range | None = None
    completion: Completion | None = None

    @property
    def interface(self) -> CommandInterface:
        """Return the inputs this gripper accepts."""
        return CommandInterface(
            self.joint,
            supports_speed=self.speed is not None,
            supports_effort=self.effort is not None,
        )


def default_config_path() -> Path:
    """Return the installed config/grippers.yaml."""
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('grasping_control')) / 'config' / 'grippers.yaml'


def _range(data: object, where: str, positive: bool) -> Range:
    if not isinstance(data, dict):
        raise ConfigurationError(f'{where}: needs numeric min, max and a unit')
    try:
        low, high, unit = float(data['min']), float(data['max']), str(data['unit'])
    except (KeyError, TypeError, ValueError) as error:
        raise ConfigurationError(f'{where}: needs numeric min, max and a unit') from error
    if not (math.isfinite(low) and math.isfinite(high)) or low >= high:
        raise ConfigurationError(f'{where}: need finite min < max, got [{low}, {high}]')
    if positive and low <= 0.0:
        raise ConfigurationError(f'{where}: min must be positive, got {low}')
    return Range(low, high, unit)


def _positive(data: dict[str, object], key: str, where: str) -> float:
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(f'{where}.{key}: needs a number')
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ConfigurationError(f'{where}.{key}: must be finite and positive, got {number}')
    return number


def _completion(data: object, where: str) -> Completion | None:
    if data is None:
        return None
    if not isinstance(data, dict):
        raise ConfigurationError(f'{where}: expected a mapping')
    return Completion(
        goal_tolerance=_positive(data, 'goal_tolerance', where),
        stall_velocity_threshold=_positive(data, 'stall_velocity_threshold', where),
        stall_timeout=_positive(data, 'stall_timeout', where),
    )


def _optional_range(data: object, where: str) -> Range | None:
    if data is None:
        return None
    if not isinstance(data, dict) or not isinstance(data.get('supported'), bool):
        raise ConfigurationError(f'{where}: needs supported: true or false')
    if not data['supported']:
        return None
    allowed = _range(data, where, positive=True)
    default = data.get('default')
    if isinstance(default, bool) or not isinstance(default, (int, float)):
        raise ConfigurationError(f'{where}: a supported input needs a numeric default')
    if not allowed.contains(float(default)):
        raise ConfigurationError(f'{where}: default {default} is outside {allowed}')
    return Range(allowed.low, allowed.high, allowed.unit, float(default))


def parse_limits(data: object) -> dict[str, GripperLimits]:
    """Parse the ``grippers`` mapping of a limits configuration."""
    if not isinstance(data, dict) or not isinstance(data.get('grippers'), dict):
        raise ConfigurationError('expected a mapping with key "grippers"')
    limits: dict[str, GripperLimits] = {}
    for name, entry in data['grippers'].items():
        if not isinstance(entry, dict) or not isinstance(entry.get('joint'), str):
            raise ConfigurationError(f'{name}: needs a joint name')
        limits[name] = GripperLimits(
            name=name,
            joint=entry['joint'],
            position=_range(entry.get('position'), f'{name}.position', positive=False),
            speed=_optional_range(entry.get('speed'), f'{name}.speed'),
            effort=_optional_range(entry.get('effort'), f'{name}.effort'),
            completion=_completion(entry.get('completion'), f'{name}.completion'),
        )
    return limits


def load_limits(path: Path | None = None) -> dict[str, GripperLimits]:
    """Load gripper limits from ``path`` (default: the installed configuration)."""
    with (path or default_config_path()).open(encoding='utf-8') as stream:
        return parse_limits(yaml.safe_load(stream))


def check_limits(command: GripperCommand, limits: GripperLimits) -> list[ValidationError]:
    """Return an OUT_OF_RANGE error for every value outside its range."""
    errors = []
    for field, value, allowed in (
        ('position', command.position, limits.position),
        ('velocity', command.speed, limits.speed),
        ('effort', command.effort, limits.effort),
    ):
        if value is not None and allowed is not None and not allowed.contains(value):
            errors.append(
                ValidationError(ErrorCode.OUT_OF_RANGE, field, f'{value} is outside {allowed}')
            )
    return errors


def validate(
    limits: GripperLimits,
    position: object,
    velocity: object = (),
    effort: object = (),
    name: object = (),
) -> ValidationResult:
    """Validate a command's structure and numbers, then its ranges."""
    result = validate_command(limits.interface, position, velocity, effort, name)
    if not result.accepted:
        return result
    assert result.command is not None
    errors = check_limits(result.command, limits)
    return ValidationResult(None, tuple(errors)) if errors else result

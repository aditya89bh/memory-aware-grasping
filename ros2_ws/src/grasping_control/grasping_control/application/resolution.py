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
Resolve and validate application commands.

A requested ``GraspCommand`` becomes a ``ResolvedCommand``: every parameter
explicit, its native translation checked with the gateway's own validation
(``GripperAdapter.checked``, the limits of grippers.yaml). The requested,
resolved and native values are all kept.

Rules:

- an omitted speed or effort takes the backend's default (grippers.yaml)
  and is listed in ``defaults_applied``; a backend without the input
  rejects it when given (UNSUPPORTED), never ignores it;
- open and release without an aperture take the widest opening;
- a speed or effort must be the gripper's own native quantity (for example
  a Robotiq torque limit in N*m is never accepted for the Franka's tendon
  force limit in N); units are never converted between quantities;
- non-finite values and values outside the range are rejected; nothing is
  clipped;
- the application execution budget (``timeout_s``) defaults to
  ``default_timeout_s`` and must not exceed the gateway's
  ``execution_timeout``: the gateway's deadline remains the authority.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from grasping_control.adapters.common import AdapterError, CommandRejectedError, GripperAdapter
from grasping_control.application.capabilities import ApplicationCapabilities, ParameterSupport
from grasping_control.application.protocol import (
    InvalidCommandError,
    OperationRefusedError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    MOTION_OPERATIONS,
    NativeParameter,
    Operation,
    ResolvedCommand,
)
from grasping_control.units import UnitError
from grasping_control.validation import ErrorCode, ValidationError

# The gateway's default execution_timeout (grasping_control.gateway.TIMEOUTS).
GATEWAY_EXECUTION_TIMEOUT = 10.0  # s


@dataclass(frozen=True)
class ResolutionPolicy:
    """Defaults that are not gripper limits."""

    default_timeout_s: float = 8.0  # application budget; below the gateway's deadline
    gateway_execution_timeout_s: float = GATEWAY_EXECUTION_TIMEOUT

    def __post_init__(self) -> None:
        """Require finite, positive budgets within the gateway's deadline."""
        for name in ('default_timeout_s', 'gateway_execution_timeout_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value}')
        if self.default_timeout_s > self.gateway_execution_timeout_s:
            raise ValueError('the default budget exceeds the gateway execution timeout')


class CapabilityResolver:
    """Resolves commands for one adapter's profile (a ``CommandResolver``)."""

    def __init__(self, adapter: GripperAdapter, policy: ResolutionPolicy | None = None) -> None:
        """Resolve for ``adapter``'s gripper and backend."""
        self.adapter = adapter
        self.capabilities = ApplicationCapabilities.from_adapter(adapter)
        self.policy = policy or ResolutionPolicy()

    def resolve(self, command: GraspCommand) -> ResolvedCommand:
        """Return the resolved command; raise OperationRefusedError (with a result) if refused."""
        try:
            return self._resolve(command)
        except _RefusalError as refusal:
            kind = UnsupportedOperationError if refusal.unsupported else InvalidCommandError
            errors = tuple(f'{e.code.value}: {e}' for e in refusal.errors)
            message = '; '.join(str(e) for e in refusal.errors)
            result = CommandResult(
                command.command_id,
                command,
                ExecutionStatus.REJECTED,
                reason=message,
                errors=errors,
            )
            raise kind(message, result) from None

    def _resolve(self, command: GraspCommand) -> ResolvedCommand:
        profile = self.capabilities
        if (command.gripper_id, command.backend_id) != (profile.gripper_id, profile.backend_id):
            raise _RefusalError(
                _error(
                    ErrorCode.MALFORMED,
                    'gripper',
                    f'command for {command.gripper_id}/{command.backend_id}, '
                    f'session is {profile.gripper_id}/{profile.backend_id}',
                )
            )
        if not profile.supports(command.operation):
            reason = profile.operations[command.operation].reason
            raise _RefusalError(
                _error(ErrorCode.UNSUPPORTED, 'operation', f'{command.operation.value}: {reason}'),
                unsupported=True,
            )
        if command.operation not in MOTION_OPERATIONS:
            raise _RefusalError(
                _error(
                    ErrorCode.UNSUPPORTED, 'operation', f'{command.operation.value} has no motion'
                ),
                unsupported=True,
            )
        defaults: list[str] = []
        aperture = self._aperture(command, defaults)
        speed = self._parameter('speed', command.speed, defaults)
        effort = self._parameter('effort', command.effort, defaults)
        timeout = command.timeout_s
        if timeout is None:
            timeout = self.policy.default_timeout_s
            defaults.append('timeout_s')
        elif timeout > self.policy.gateway_execution_timeout_s:
            raise _RefusalError(
                _error(
                    ErrorCode.OUT_OF_RANGE,
                    'timeout_s',
                    f'{timeout} s exceeds the gateway execution timeout '
                    f'({self.policy.gateway_execution_timeout_s} s)',
                )
            )
        try:
            native = self.adapter.native_command(
                aperture,
                None if speed is None else speed.value,
                None if effort is None else effort.value,
            )
        except CommandRejectedError as error:
            raise _RefusalError(*error.errors) from None
        except (AdapterError, UnitError) as error:
            raise _RefusalError(_error(ErrorCode.MALFORMED, 'aperture', str(error))) from None
        return ResolvedCommand(command, aperture, speed, effort, timeout, native, tuple(defaults))

    def _aperture(self, command: GraspCommand, defaults: list[str]) -> float:
        support = self.capabilities.parameters.get('aperture')
        if support is None:
            raise _RefusalError(
                _error(ErrorCode.UNSUPPORTED, 'aperture', 'no aperture translation is available'),
                unsupported=True,
            )
        aperture = command.aperture_m
        if aperture is None:
            if command.operation not in (Operation.OPEN, Operation.RELEASE):
                raise _RefusalError(
                    _error(ErrorCode.MISSING, 'aperture', 'an aperture is required')
                )
            defaults.append('aperture')
            return support.limits.high
        _check_range(support, aperture)
        return aperture

    def _parameter(
        self, name: str, given: NativeParameter | None, defaults: list[str]
    ) -> NativeParameter | None:
        support = self.capabilities.parameters.get(name)
        if support is None:
            if given is not None:
                raise _RefusalError(
                    _error(
                        ErrorCode.UNSUPPORTED,
                        name,
                        f'the {self.capabilities.backend_id} backend has no {name} input',
                    ),
                    unsupported=True,
                )
            return None
        assert support.semantic is not None  # ApplicationCapabilities requires it
        if given is None:
            if support.default is None:
                raise _RefusalError(_error(ErrorCode.MISSING, name, 'no default is configured'))
            defaults.append(name)
            return NativeParameter(support.default, support.unit, support.semantic)
        if given.quantity != support.semantic:
            raise _RefusalError(
                _error(
                    ErrorCode.UNSUPPORTED,
                    name,
                    f"{given.quantity} ({given.unit}) is not this gripper's "
                    f'{support.semantic} ({support.unit}); quantities are never converted',
                ),
                unsupported=True,
            )
        _check_range(support, given.value)
        return given


class _RefusalError(Exception):
    def __init__(self, *errors: ValidationError, unsupported: bool = False) -> None:
        super().__init__('; '.join(str(e) for e in errors))
        self.errors = errors
        self.unsupported = unsupported


def _error(code: ErrorCode, field: str, message: str) -> ValidationError:
    return ValidationError(code, field, message)


def _check_range(support: ParameterSupport, value: float) -> None:
    if not math.isfinite(value):
        raise _RefusalError(_error(ErrorCode.NOT_FINITE, support.name, f'{value} is not finite'))
    if not support.limits.contains(value):
        raise _RefusalError(
            _error(
                ErrorCode.OUT_OF_RANGE,
                support.name,
                f'{value} {support.unit} is outside {support.limits} (never clipped)',
            )
        )


__all__ = ['CapabilityResolver', 'OperationRefusedError', 'ResolutionPolicy']

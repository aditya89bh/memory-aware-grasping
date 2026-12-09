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
The application's view of a gripper's capabilities.

Built from the existing capability profile (grasping_control.capabilities)
and the adapter's translation; it adds no data of its own. It answers what
an application may do with this gripper and backend: which operations are
supported (and why not), which command parameters exist with their
semantics, units, ranges and defaults, and which quantities can be
observed.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from grasping_control.adapters.common import GripperAdapter
from grasping_control.application.operations import blocker
from grasping_control.application.records import Operation
from grasping_control.capabilities import (
    CapabilityError,
    GripperCapabilities,
    KNOWN_OPERATIONS,
    Observation,
)
from grasping_control.limits import Range

# The application parameters of motion operations.
PARAMETERS = ('aperture', 'speed', 'effort')

assert {operation.value for operation in Operation} == set(KNOWN_OPERATIONS)


@dataclass(frozen=True)
class OperationSupport:
    """Whether an operation is supported, and why not."""

    operation: Operation
    supported: bool
    reason: str = ''  # why it is unsupported


def _support(profile: GripperCapabilities, operation: Operation) -> OperationSupport:
    """Supported only if the profile allows it and the application validated it."""
    if not profile.supports(operation.value):
        return OperationSupport(operation, False, profile.unsupported_reason(operation.value))
    missing = blocker(operation)
    if missing:
        return OperationSupport(operation, False, f'not validated by the application: {missing}')
    return OperationSupport(operation, True)


@dataclass(frozen=True)
class ParameterSupport:
    """A command parameter the application can give."""

    name: str  # aperture, speed or effort
    unit: str
    meaning: str
    limits: Range  # in ``unit``; translated for aperture, native otherwise
    semantic: str | None = None  # speed and effort: the native quantity limited

    @property
    def default(self) -> float | None:
        """Return the value used when a command omits the parameter."""
        return self.limits.default


@dataclass(frozen=True)
class ApplicationCapabilities:
    """Operations, parameters and observations of one gripper and backend."""

    profile: GripperCapabilities
    operations: Mapping[Operation, OperationSupport]
    parameters: Mapping[str, ParameterSupport]  # only supported parameters
    translated_limits: Mapping[str, Range]

    @classmethod
    def from_adapter(cls, adapter: GripperAdapter) -> ApplicationCapabilities:
        """Describe what ``adapter``'s profile lets an application do."""
        profile = adapter.capabilities
        translated = adapter.translated_limits()
        operations = {operation: _support(profile, operation) for operation in Operation}
        parameters: dict[str, ParameterSupport] = {}
        aperture = profile['aperture']
        if aperture.commandable and 'aperture' in translated:
            parameters['aperture'] = ParameterSupport(
                'aperture', aperture.unit, aperture.meaning, translated['aperture']
            )
        for name in ('speed', 'effort'):
            quantity = profile[name]
            if quantity.command_range is not None:
                if quantity.semantic is None:
                    raise CapabilityError(f'{profile.gripper_id}: {name} has no semantic')
                parameters[name] = ParameterSupport(
                    name,
                    quantity.unit,
                    quantity.meaning,
                    quantity.command_range,
                    quantity.semantic,
                )
        return cls(profile, operations, parameters, translated)

    @property
    def gripper_id(self) -> str:
        """Return the gripper."""
        return self.profile.gripper_id

    @property
    def backend_id(self) -> str:
        """Return the backend."""
        return self.profile.backend_id

    @property
    def native_units(self) -> dict[str, str]:
        """Return the unit of each native command quantity."""
        return self.profile.native_units

    @property
    def restrictions(self) -> tuple[str, ...]:
        """Return the backend-specific restrictions."""
        return self.profile.restrictions

    def supports(self, operation: Operation) -> bool:
        """Return whether ``operation`` is supported."""
        return self.operations[operation].supported

    def supported_operations(self) -> list[Operation]:
        """Return the supported operations."""
        return [op for op, support in self.operations.items() if support.supported]

    def observations(self) -> dict[str, Observation]:
        """Return how each quantity can be observed."""
        return {name: q.observation for name, q in self.profile.quantities.items()}

    def available_observations(self) -> list[str]:
        """Return the quantities an application can read (measured or estimated)."""
        return self.profile.with_observation(Observation.OBSERVABLE, Observation.ESTIMATED)

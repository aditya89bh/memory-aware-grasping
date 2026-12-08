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
"""Types and behaviour shared by the gripper adapters (not an interface)."""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.capabilities import CapabilityCatalog, GripperCapabilities


class AdapterError(ValueError):
    """A request cannot be translated for this gripper."""


@dataclass(frozen=True)
class NativeCommand:
    """A gateway command in the gripper's native joint units."""

    joint: str
    position: float
    speed: float | None = None  # None: the gateway applies its default
    effort: float | None = None  # None: the gateway applies its default


class GripperAdapter:
    """Shared part of an adapter: the profile it was built for."""

    GRIPPER_ID = ''

    def __init__(self, capabilities: GripperCapabilities) -> None:
        """Bind the adapter to a capability profile of its gripper."""
        if capabilities.gripper_id != self.GRIPPER_ID:
            raise AdapterError(
                f'{type(self).__name__} needs a {self.GRIPPER_ID} profile, '
                f'got {capabilities.gripper_id}'
            )
        self.capabilities = capabilities

    @classmethod
    def from_catalog(cls, catalog: CapabilityCatalog, backend: str) -> GripperAdapter:
        """Return the adapter for ``backend``, with the discovered profile."""
        return cls(catalog.get(cls.GRIPPER_ID, backend))

    @property
    def joint(self) -> str:
        """Return the native, commanded joint."""
        return self.capabilities.joint

    @property
    def backend(self) -> str:
        """Return the gateway backend the profile describes."""
        return self.capabilities.backend_id

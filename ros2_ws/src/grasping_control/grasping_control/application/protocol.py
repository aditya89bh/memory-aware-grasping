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
The common gripper protocol: what a policy may ask of any gripper.

A structural ``typing.Protocol``: any implementation with these methods can
be substituted (the session in grasping_control.application.session is the
one implementation). Gripper-specific translation stays in the adapters.

Operations and behaviour:

=================  ==========================================================
Operation          Behaviour
=================  ==========================================================
get_capabilities   the profile of this gripper and backend (never fails)
get_observations   the latest application observation, with its validity
open               move to an opening (default: the widest); no object expected
move               move to an aperture
grasp              close to an aperture to grip an object; an *attempt*:
                   completion does not mean an object is held
release            explicitly open to let go of an object
hold               maintain a validated grip: **unsupported** until validated
stop               cease commanded motion: **unsupported** until validated
=================  ==========================================================

Motion operations return a ``CommandHandle`` at once and never block. The
handle completes with a ``CommandResult`` (execution status only). A
command that cannot be dispatched raises an ``OperationRefusedError``
subclass *before* any motion is commanded; the exception carries a
REJECTED ``CommandResult`` for the record:

- ``UnsupportedOperationError``: the profile does not support the operation
  or a parameter (for example speed with the servo backend, or hold);
- ``InvalidCommandError``: a value is non-finite, of the wrong quantity or
  out of range (never clipped);
- ``BusyError``: another command of this gripper is active (no implicit
  preemption);
- ``RecoveryRequiredError``: an earlier command ended unresolved, and
  ``recover`` must succeed first;
- ``GripEngagedError``: a grasp may be holding an object; only an explicit
  release is accepted (no open, move or new grasp);
- ``NotReadyError``: the gateway or fresh observations are not available.

Cancellation is an operation on an active handle (``CommandHandle.cancel``).
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Protocol, runtime_checkable

from grasping_control.application.capabilities import ApplicationCapabilities
from grasping_control.application.records import (
    CommandResult,
    NativeParameter,
    ObservationSnapshot,
    Operation,
)


class OperationRefusedError(Exception):
    """A command was refused before dispatch; nothing was commanded."""

    def __init__(self, message: str, result: CommandResult | None = None) -> None:
        """Keep the REJECTED result, when a command was formed."""
        super().__init__(message)
        self.result = result


class UnsupportedOperationError(OperationRefusedError):
    """The operation or a parameter is not supported by this gripper and backend."""


class InvalidCommandError(OperationRefusedError):
    """A value is non-finite, of the wrong quantity or out of range."""


class BusyError(OperationRefusedError):
    """Another command of this gripper is active."""


class RecoveryRequiredError(OperationRefusedError):
    """An earlier command ended unresolved; explicit recovery is needed."""


class GripEngagedError(OperationRefusedError):
    """A grasp may be holding an object; only an explicit release is accepted."""


class NotReadyError(OperationRefusedError):
    """The gateway or fresh observations are not available."""


@runtime_checkable
class CommandHandle(Protocol):
    """An active or finished command."""

    @property
    def command_id(self) -> str:
        """Return the command's identifier."""
        ...

    @property
    def operation(self) -> Operation:
        """Return the operation."""
        ...

    def done(self) -> bool:
        """Return whether the command has a terminal result."""
        ...

    def result(self) -> CommandResult | None:
        """Return the terminal result, or None while the command is active."""
        ...

    def cancel(self) -> None:
        """Request cancellation; the result reports whether it took effect."""
        ...

    def add_done_callback(self, callback: Callable[[CommandResult], None]) -> None:
        """Call ``callback`` with the result once the command ends."""
        ...


@runtime_checkable
class GripperProtocol(Protocol):
    """Operations a policy may use, for any gripper (see the module documentation)."""

    def get_capabilities(self) -> ApplicationCapabilities:
        """Return the capability profile of this gripper and backend."""
        ...

    def get_observations(self) -> ObservationSnapshot:
        """Return the latest observation; readings say whether they are current."""
        ...

    def open(  # noqa: A003, RUF100 (the specified operation name)
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Move to an opening (default: the widest)."""
        ...

    def move(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Move to an aperture."""
        ...

    def grasp(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Close towards an aperture to grip an object (an attempt)."""
        ...

    def release(
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        """Explicitly open to let go of an object (default: the widest opening)."""
        ...

    def hold(self, timeout_s: float | None = None) -> CommandHandle:
        """Maintain a validated grip; UnsupportedOperationError until validated."""
        ...

    def stop(self) -> CommandHandle:
        """Cease commanded motion; UnsupportedOperationError until validated."""
        ...

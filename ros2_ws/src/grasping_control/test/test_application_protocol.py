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
"""The common gripper protocol: structure, substitution and refusals."""

from collections.abc import Callable
import inspect

from grasping_control.application import protocol
from grasping_control.application.capabilities import ApplicationCapabilities
from grasping_control.application.protocol import (
    BusyError,
    CommandHandle,
    GripperProtocol,
    InvalidCommandError,
    NotReadyError,
    OperationRefusedError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    GraspCommand,
    NativeParameter,
    ObservationSnapshot,
    Operation,
)
import pytest

OPERATIONS = (
    'get_capabilities',
    'open',
    'move',
    'grasp',
    'get_observations',
    'hold',
    'release',
    'stop',
)


class _Handle:
    """A finished handle, for structural checks."""

    def __init__(self, result: CommandResult) -> None:
        self._result = result

    @property
    def command_id(self) -> str:
        return self._result.command_id

    @property
    def operation(self) -> Operation:
        return self._result.request.operation

    def done(self) -> bool:
        return True

    def result(self) -> CommandResult | None:
        return self._result

    def cancel(self) -> None:
        pass

    def add_done_callback(self, callback: Callable[[CommandResult], None]) -> None:
        callback(self._result)


class _Refusing:
    """A gripper that refuses everything: still a GripperProtocol."""

    def get_capabilities(self) -> ApplicationCapabilities:
        raise NotImplementedError

    def get_observations(self) -> ObservationSnapshot:
        raise NotImplementedError

    def _refuse(self, operation: Operation) -> CommandHandle:
        command = GraspCommand('c', operation, 'g', 'b', aperture_m=0.0)
        result = CommandResult('c', command, ExecutionStatus.REJECTED, reason='refused')
        raise UnsupportedOperationError(f'{operation.value} is unsupported', result)

    def open(  # noqa: A003, RUF100 (the specified operation name)
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        return self._refuse(Operation.OPEN)

    def move(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        return self._refuse(Operation.MOVE)

    def grasp(
        self,
        aperture_m: float,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        return self._refuse(Operation.GRASP)

    def release(
        self,
        aperture_m: float | None = None,
        speed: NativeParameter | None = None,
        effort: NativeParameter | None = None,
        timeout_s: float | None = None,
    ) -> CommandHandle:
        return self._refuse(Operation.RELEASE)

    def hold(self, timeout_s: float | None = None) -> CommandHandle:
        return self._refuse(Operation.HOLD)

    def stop(self) -> CommandHandle:
        return self._refuse(Operation.STOP)


def test_the_protocol_lists_the_application_operations() -> None:
    members = {
        name
        for name, _ in inspect.getmembers(GripperProtocol, inspect.isfunction)
        if not name.startswith('_')
    }
    assert members == set(OPERATIONS)
    # Every operation is typed.
    for name in OPERATIONS:
        hints = inspect.get_annotations(getattr(GripperProtocol, name))
        assert 'return' in hints, name


def test_any_structural_implementation_can_be_substituted() -> None:
    gripper: GripperProtocol = _Refusing()
    assert isinstance(gripper, GripperProtocol)
    assert not isinstance(object(), GripperProtocol)
    command = GraspCommand('c', Operation.OPEN, 'g', 'b')
    handle: CommandHandle = _Handle(
        CommandResult('c', command, ExecutionStatus.REJECTED, reason='x')
    )
    assert isinstance(handle, CommandHandle)
    seen: list[CommandResult] = []
    handle.add_done_callback(seen.append)
    assert seen and handle.done()


@pytest.mark.parametrize('operation', ['open', 'move', 'grasp', 'release', 'hold', 'stop'])
def test_refusals_carry_a_rejected_result(operation: str) -> None:
    gripper = _Refusing()
    method = getattr(gripper, operation)
    arguments = (0.0,) if operation in ('move', 'grasp') else ()
    with pytest.raises(OperationRefusedError) as refused:
        method(*arguments)
    result = refused.value.result
    assert result is not None
    assert result.status is ExecutionStatus.REJECTED and not result.accepted


def test_refusal_kinds() -> None:
    for kind in (
        UnsupportedOperationError,
        InvalidCommandError,
        BusyError,
        RecoveryRequiredError,
        NotReadyError,
    ):
        assert issubclass(kind, OperationRefusedError)
        assert kind.__name__ in protocol.__doc__  # documented behaviour

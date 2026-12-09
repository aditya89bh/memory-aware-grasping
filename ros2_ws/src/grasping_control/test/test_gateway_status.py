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
The gateway's controller status polling survives a lost response.

Under load the controller manager can fail to deliver a list_controllers
response (03D: "failed to send response ... (timeout)"). The gateway used
to wait for it forever and stayed not ready for the whole start-up timeout.
A request unanswered for STATUS_REQUEST_TIMEOUT is now dropped and sent
again.
"""

from types import SimpleNamespace

from grasping_control.gateway import GripperCommandGateway, STATUS_REQUEST_TIMEOUT
import pytest
from rclpy.task import Future


class _Client:
    """A list_controllers client whose requests are answered only on demand."""

    def __init__(self) -> None:
        self.sent: list[Future] = []
        self.removed: list[Future] = []

    def service_is_ready(self) -> bool:
        return True

    def call_async(self, _request: object) -> Future:
        future = Future()  # type: ignore[no-untyped-call]
        self.sent.append(future)
        return future

    def remove_pending_request(self, future: Future) -> None:
        self.removed.append(future)


class _Logger:
    def __init__(self) -> None:
        self.warnings: list[str] = []

    def warning(self, message: str) -> None:
        self.warnings.append(message)


def _gateway() -> SimpleNamespace:
    """Return the state the status methods use, without a ROS node."""
    logger = _Logger()
    state = SimpleNamespace(
        _status_pending=None,
        _status_sent=0.0,
        _status_lost=0,
        _status_time=None,
        _controller_state=None,
        _controller_name='gripper_controller',
        _list_controllers=_Client(),
        _log_readiness_change=lambda: None,
        get_logger=lambda: logger,
        logger=logger,
    )

    def on_status(future: Future) -> None:
        GripperCommandGateway._on_status(state, future)  # type: ignore[arg-type]

    state._on_status = on_status
    return state


def _poll(state: SimpleNamespace) -> None:
    GripperCommandGateway._poll_status(state)  # type: ignore[arg-type]


def _answer(future: Future, controller_state: str) -> None:
    controller = SimpleNamespace(name='gripper_controller', state=controller_state)
    future.set_result(SimpleNamespace(controller=[controller]))  # type: ignore[no-untyped-call]


def test_one_request_at_a_time_while_answered(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = [100.0]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    state = _gateway()
    _poll(state)
    _poll(state)
    assert len(state._list_controllers.sent) == 1
    _answer(state._list_controllers.sent[0], 'active')
    assert state._controller_state == 'active' and state._status_time == 100.0
    _poll(state)
    assert len(state._list_controllers.sent) == 2


def test_a_lost_response_is_dropped_and_the_request_sent_again(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = [100.0]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    state = _gateway()
    _poll(state)
    lost = state._list_controllers.sent[0]
    clock[0] += STATUS_REQUEST_TIMEOUT / 2
    _poll(state)
    assert len(state._list_controllers.sent) == 1  # still waiting
    clock[0] += STATUS_REQUEST_TIMEOUT
    _poll(state)
    assert state._list_controllers.removed == [lost]
    assert len(state._list_controllers.sent) == 2
    assert state._status_lost == 1 and len(state.logger.warnings) == 1
    _answer(state._list_controllers.sent[1], 'active')
    assert state._controller_state == 'active'
    assert state._status_pending is None


def test_a_late_answer_to_a_dropped_request_is_harmless(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = [100.0]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    state = _gateway()
    _poll(state)
    clock[0] += 2 * STATUS_REQUEST_TIMEOUT
    _poll(state)
    first, second = state._list_controllers.sent
    _answer(first, 'inactive')  # late: the newer request stays pending
    assert state._status_pending is second
    _answer(second, 'active')
    assert state._controller_state == 'active'

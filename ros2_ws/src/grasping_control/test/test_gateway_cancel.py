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
A cancellation accepted while the forwarded goal is being registered is not lost.

rclpy's action server calls the gateway's cancel callback and marks the goal
as cancelling only after the callback returns. The gateway registered the
forwarded goal and then read ``is_cancel_requested``; when that fell between
the callback's lookup and rclpy's state change, neither side cancelled the
forwarded goal, and the controller completed it (04A: the Robotiq servo
``test_grasp_cycle`` failure "4 != 5", where the controller never logged
the cancellation). Registration and the callback now exchange the request
under a lock.
"""

import threading
from types import SimpleNamespace

from grasping_control.adjustment import EffortArbiter
from grasping_control.gateway import GripperCommandGateway
from rclpy.action.server import CancelResponse


class _Forwarded:
    def __init__(self) -> None:
        self.cancels = 0

    def cancel_goal_async(self) -> None:
        self.cancels += 1


def _handle() -> SimpleNamespace:
    # rclpy has not yet marked the goal as cancelling in either order below.
    return SimpleNamespace(
        goal_id=SimpleNamespace(uuid=bytes(range(16))), is_cancel_requested=False
    )


def _gateway() -> SimpleNamespace:
    state = SimpleNamespace(
        _cancel_lock=threading.Lock(),
        _cancels=set(),
        _forwarded={},
        _result_waits={},
        # Adjustments for a goal being cancelled are refused (04B C08).
        _arbiter=EffortArbiter('finger_joint1', None),
    )

    def bound_by_cancel(key: bytes) -> None:
        GripperCommandGateway._bound_by_cancel(state, key)  # type: ignore[arg-type]

    state._bound_by_cancel = bound_by_cancel
    return state


def _cancel(state: SimpleNamespace, handle: SimpleNamespace) -> CancelResponse:
    return GripperCommandGateway._on_cancel(state, handle)  # type: ignore[arg-type]


def _register(state: SimpleNamespace, handle: SimpleNamespace, forwarded: _Forwarded) -> bool:
    register = GripperCommandGateway._register_forwarded
    return register(state, handle, forwarded)  # type: ignore[arg-type]


def test_a_cancellation_before_registration_is_handed_over() -> None:
    state, handle, forwarded = _gateway(), _handle(), _Forwarded()
    assert _cancel(state, handle) is CancelResponse.ACCEPT  # nothing forwarded yet
    assert forwarded.cancels == 0
    assert _register(state, handle, forwarded)  # the gateway must cancel it now
    assert GripperCommandGateway._cancel_requested(state, handle)  # type: ignore[arg-type]


def test_a_cancellation_after_registration_cancels_the_forwarded_goal() -> None:
    state, handle, forwarded = _gateway(), _handle(), _Forwarded()
    assert not _register(state, handle, forwarded)
    assert _cancel(state, handle) is CancelResponse.ACCEPT
    assert forwarded.cancels == 1
    # No effort adjustment for it until it ends.
    assert bytes(handle.goal_id.uuid).hex() in state._arbiter.cancelling


def test_no_cancellation_no_request() -> None:
    state, handle, forwarded = _gateway(), _handle(), _Forwarded()
    assert not _register(state, handle, forwarded)
    assert not GripperCommandGateway._cancel_requested(state, handle)  # type: ignore[arg-type]
    assert forwarded.cancels == 0

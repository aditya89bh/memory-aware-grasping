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
The gateway's bounded waits.

A wait for an action in time is met only if the gateway observes the
completion by its deadline; a wait for a confirmation is met whenever the
confirmation is observed. A wait expires only on the deadline check after the
one that first found it expired, so that a result that arrived while the
gateway was stalled is served before the wait is declared expired.
"""

import threading
import time
from types import SimpleNamespace

from grasping_control.gateway import GripperCommandGateway
from rclpy.task import Future


def _gateway() -> SimpleNamespace:
    """Return the state the wait methods use, without a ROS node."""
    return SimpleNamespace(_waits=[], _waits_lock=threading.Lock())


def _bounded(gateway: SimpleNamespace, future: Future, deadline: float, **kwargs: bool) -> Future:
    bounded = GripperCommandGateway._bounded
    return bounded(gateway, future, deadline, **kwargs)  # type: ignore[arg-type]


def _done(future: Future) -> bool:
    return bool(future.done())  # type: ignore[no-untyped-call]


def _result(future: Future) -> object:
    return future.result()  # type: ignore[no-untyped-call]


def _finish(future: Future) -> None:
    future.set_result(None)  # type: ignore[no-untyped-call]


def _new() -> Future:
    return Future()  # type: ignore[no-untyped-call]


def _expire(gateway: SimpleNamespace) -> None:
    GripperCommandGateway._expire_waits(gateway)  # type: ignore[arg-type]


def test_a_completion_by_the_deadline_is_in_time() -> None:
    gateway = _gateway()
    future = _new()
    waiter = _bounded(gateway, future, time.monotonic() + 10.0)
    _finish(future)
    assert _done(waiter) and _result(waiter) is True


def test_a_completion_observed_after_the_deadline_is_not_in_time() -> None:
    gateway = _gateway()
    future = _new()
    waiter = _bounded(gateway, future, time.monotonic() - 0.1)
    _finish(future)
    assert _result(waiter) is False


def test_a_confirmation_observed_after_the_deadline_still_counts() -> None:
    gateway = _gateway()
    future = _new()
    waiter = _bounded(gateway, future, time.monotonic() - 0.1, confirmation=True)
    _finish(future)
    assert _result(waiter) is True


def test_a_wait_expires_on_the_second_check() -> None:
    gateway = _gateway()
    waiter = _bounded(gateway, _new(), time.monotonic() - 0.1)
    _expire(gateway)
    assert not _done(waiter)
    _expire(gateway)
    assert _done(waiter) and _result(waiter) is False
    assert gateway._waits == []


def test_a_result_served_between_the_checks_is_taken_into_account() -> None:
    # After a stall the deadline check runs first, then the result that
    # arrived during the stall: the confirmation counts.
    gateway = _gateway()
    future = _new()
    waiter = _bounded(gateway, future, time.monotonic() - 0.1, confirmation=True)
    _expire(gateway)
    _finish(future)
    _expire(gateway)
    assert _result(waiter) is True


def test_a_wait_before_its_deadline_is_left_alone() -> None:
    gateway = _gateway()
    waiter = _bounded(gateway, _new(), time.monotonic() + 10.0)
    _expire(gateway)
    _expire(gateway)
    assert not _done(waiter)
    assert len(gateway._waits) == 1

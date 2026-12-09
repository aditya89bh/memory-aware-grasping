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
The gateway transport asks for readiness again when a request is lost.

A readiness request can go unanswered, for example when it reaches a
gateway that is being restarted. The transport must not wait for it
forever (readiness would stay unknown): after ``ready_max_age_s`` it
abandons the request and sends a new one.
"""

from collections.abc import Iterator
import time

from grasping_control.application.ros import GatewayTransport
import pytest
import rclpy
from rclpy.node import Node
from rclpy.task import Future
from std_srvs.srv import Trigger


class LosingTrigger:
    """A readiness client whose requests are answered only by the test."""

    def __init__(self) -> None:
        """Start with nothing sent."""
        self.sent: list[Future] = []
        self.abandoned: list[Future] = []

    def service_is_ready(self) -> bool:
        return True

    def call_async(self, request: Trigger.Request) -> Future:
        future = Future()  # type: ignore[no-untyped-call]
        self.sent.append(future)
        return future

    def remove_pending_request(self, future: Future) -> None:
        self.abandoned.append(future)


@pytest.fixture
def node() -> Iterator[Node]:
    rclpy.init()
    created = rclpy.create_node('test_gateway_transport')
    try:
        yield created
    finally:
        created.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()


def test_lost_readiness_request_is_sent_again(node: Node) -> None:
    transport = GatewayTransport(node, ready_max_age_s=0.2)
    trigger = LosingTrigger()
    transport._trigger = trigger  # type: ignore[assignment]

    transport._poll_ready()
    transport._poll_ready()
    assert len(trigger.sent) == 1  # one request at a time

    time.sleep(0.25)  # the first request is never answered
    transport._poll_ready()
    assert trigger.abandoned == [trigger.sent[0]]
    assert len(trigger.sent) == 2

    answer = Trigger.Response(success=True, message='')
    trigger.sent[1].set_result(answer)  # type: ignore[no-untyped-call]
    assert transport._ready is not None and transport._ready[1]
    # Answered: the next poll sends a fresh request.
    transport._poll_ready()
    assert len(trigger.sent) == 3


def test_answered_request_is_not_abandoned(node: Node) -> None:
    transport = GatewayTransport(node, ready_max_age_s=0.2)
    trigger = LosingTrigger()
    transport._trigger = trigger  # type: ignore[assignment]
    transport._poll_ready()
    trigger.sent[0].set_result(  # type: ignore[no-untyped-call]
        Trigger.Response(success=False, message='busy')
    )
    time.sleep(0.25)
    transport._poll_ready()
    assert trigger.abandoned == []
    assert transport._ready is not None and transport._ready[2] == 'busy'

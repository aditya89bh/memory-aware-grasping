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

"""Helpers for ROS 2 integration tests of the gripper command gateway."""

from __future__ import annotations

import time

from grasping_control.gateway import READY_SERVICE
from grasping_simulation.ros_testing import (
    call_service,
    GripperCommandOutcome,
    JointStateMonitor,
    send_gripper_command,
)
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger

READY_ATTEMPT = 2.0  # s per /gripper/ready request


def wait_for_gateway_ready(node: Node, timeout: float) -> None:
    """
    Wait until ``/gripper/ready`` reports the gripper ready.

    Raise TimeoutError with the last reported reason otherwise.
    """
    client = node.create_client(Trigger, READY_SERVICE)
    deadline = time.monotonic() + timeout
    message = 'no answer'
    try:
        while time.monotonic() < deadline:
            # Each attempt is short: a request sent while the service is still
            # being discovered can be lost, and is then sent again.
            attempt = min(READY_ATTEMPT, max(deadline - time.monotonic(), 0.1))
            try:
                response = call_service(node, client, Trigger.Request(), attempt)
            except TimeoutError:
                continue
            assert isinstance(response, Trigger.Response)
            if response.success:
                return
            message = response.message
            time.sleep(0.1)
    finally:
        node.destroy_client(client)
    raise TimeoutError(f'gripper not ready: {message}')


def wait_at_rest(
    node: Node,
    joints: JointStateMonitor,
    joint: str,
    tolerance: float,
    window: float = 0.3,
    timeout: float = 5.0,
) -> float:
    """
    Wait until ``joint`` moved less than ``tolerance`` for ``window`` seconds.

    Return the position at rest; raise TimeoutError if it keeps moving.
    """
    deadline = time.monotonic() + timeout
    recent: list[tuple[float, float]] = []
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
        position = joints.position(joint)
        if position is None:
            continue
        now = time.monotonic()
        recent = [(t, p) for t, p in recent if t >= now - window] + [(now, position)]
        values = [p for _, p in recent]
        if recent[0][0] <= now - window + 0.02 and max(values) - min(values) < tolerance:
            return position
    raise TimeoutError(f'{joint} did not come to rest within {timeout} s')


def send_command(
    node: Node,
    client: ActionClient,
    position: float | list[float],
    timeout: float,
    velocity: float | None = None,
    effort: float | None = None,
) -> GripperCommandOutcome:
    """
    Wait until the gateway is ready, then send a goal and wait for its end.

    For goals that are meant to execute: under load the gateway can be
    briefly not ready (and then rightly rejects goals).
    """
    wait_for_gateway_ready(node, timeout)
    return send_gripper_command(node, client, position, timeout, velocity, effort)

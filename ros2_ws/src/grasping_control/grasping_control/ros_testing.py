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
from grasping_simulation.ros_testing import call_service
from rclpy.node import Node
from std_srvs.srv import Trigger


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
            try:
                response = call_service(
                    node, client, Trigger.Request(), max(deadline - time.monotonic(), 0.1)
                )
            except TimeoutError:
                break
            assert isinstance(response, Trigger.Response)
            if response.success:
                return
            message = response.message
            time.sleep(0.1)
    finally:
        node.destroy_client(client)
    raise TimeoutError(f'gripper not ready: {message}')

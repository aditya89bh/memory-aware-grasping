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
Send adapter commands through the gripper command gateway.

Reuses the gateway's ``/gripper/command`` action; validation, limits,
readiness and deadlines stay in the gateway. Temporary: no new interface.
"""

from __future__ import annotations

from control_msgs.action import ParallelGripperCommand
from grasping_control.adapters.common import NativeCommand
from grasping_control.boundary import SUPPORTED_INTERFACES
from rclpy.action.client import ActionClient
from rclpy.node import Node
from rclpy.task import Future

COMMAND_ACTION = '/gripper/command'
assert COMMAND_ACTION in SUPPORTED_INTERFACES


def goal_for(command: NativeCommand) -> ParallelGripperCommand.Goal:
    """Return the ParallelGripperCommand goal for ``command`` (one joint)."""
    goal = ParallelGripperCommand.Goal()
    goal.command.name = [command.joint]
    goal.command.position = [command.position]
    if command.speed is not None:
        goal.command.velocity = [command.speed]
    if command.effort is not None:
        goal.command.effort = [command.effort]
    return goal


class GatewayClient:
    """A client of the gateway's command action."""

    def __init__(self, node: Node, action: str = COMMAND_ACTION) -> None:
        """Create the action client for ``action`` on ``node``."""
        self._client = ActionClient(  # type: ignore[no-untyped-call]
            node, ParallelGripperCommand, action
        )

    def wait_for_gateway(self, timeout: float) -> bool:
        """Return whether the gateway's action server appeared within ``timeout`` s."""
        ready = self._client.wait_for_server(timeout_sec=timeout)  # type: ignore[no-untyped-call]
        return bool(ready)

    def server_ready(self) -> bool:
        """Return whether the gateway's action server is available now (never waits)."""
        return bool(self._client.server_is_ready())  # type: ignore[no-untyped-call]

    def send(self, command: NativeCommand) -> Future:
        """Send ``command``; return the future of the goal handle."""
        future: Future = self._client.send_goal_async(  # type: ignore[no-untyped-call]
            goal_for(command)
        )
        return future

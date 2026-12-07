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

"""Helpers for ROS 2 integration tests of the simulation."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import time
from typing import TypeVar

from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action.client import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

MsgT = TypeVar('MsgT')


def spin_until(
    node: Node, predicate: Callable[[], bool], timeout: float, period: float = 0.05
) -> bool:
    """
    Spin ``node`` until ``predicate`` is true or ``timeout`` (wall seconds) expires.

    Return whether the predicate became true.
    """
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        rclpy.spin_once(node, timeout_sec=period)
    return predicate()


def call_service(node: Node, client: Client, request: object, timeout: float) -> object:
    """Call a service and wait for the response; raise TimeoutError on failure."""
    if not client.wait_for_service(timeout_sec=timeout):
        raise TimeoutError(f'service {client.srv_name} not available')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    # rclpy's Future is not annotated.
    result: object = future.result() if future.done() else None  # type: ignore[no-untyped-call]
    if result is None:
        raise TimeoutError(f'no response from {client.srv_name}')
    return result


def wait_for_active_controllers(
    node: Node, names: set[str], timeout: float, controller_manager: str = '/controller_manager'
) -> dict[str, str]:
    """
    Wait until all ``names`` are active; return the final controller states.

    Raise TimeoutError listing the controllers that did not become active.
    """
    client = node.create_client(ListControllers, f'{controller_manager}/list_controllers')
    deadline = time.monotonic() + timeout
    states: dict[str, str] = {}
    try:
        while time.monotonic() < deadline:
            remaining = max(deadline - time.monotonic(), 0.1)
            try:
                response = call_service(node, client, ListControllers.Request(), remaining)
            except TimeoutError:
                break
            assert isinstance(response, ListControllers.Response)
            states = {controller.name: controller.state for controller in response.controller}
            if all(states.get(name) == 'active' for name in names):
                return states
            time.sleep(0.2)
    finally:
        node.destroy_client(client)
    inactive = sorted(name for name in names if states.get(name) != 'active')
    raise TimeoutError(f'controllers not active: {inactive} (states: {states})')


class JointStateMonitor:
    """Keep the latest /joint_states message and the positions by joint name."""

    def __init__(self, node: Node, topic: str = '/joint_states') -> None:
        """Subscribe to ``topic`` on ``node``."""
        self.latest: JointState | None = None
        self.count = 0
        self._subscription = node.create_subscription(
            JointState, topic, self._callback, qos_profile_sensor_data
        )

    def _callback(self, message: JointState) -> None:
        self.latest = message
        self.count += 1

    def position(self, joint: str) -> float | None:
        """Return the latest position of ``joint``, or None if not received yet."""
        if self.latest is None or joint not in self.latest.name:
            return None
        return float(self.latest.position[self.latest.name.index(joint)])


@dataclass(frozen=True)
class GripperCommandOutcome:
    """Terminal action status and result of a ParallelGripperCommand goal."""

    accepted: bool
    status: int | None = None  # action_msgs/GoalStatus code; None if rejected
    position: float | None = None  # result.state.position[0]
    effort: float | None = (
        None  # result.state.effort[0]: the controller's command, not a measurement
    )
    stalled: bool | None = None
    reached_goal: bool | None = None


def send_gripper_command(
    node: Node,
    client: ActionClient,
    position: float | list[float],
    timeout: float,
    velocity: float | None = None,
    effort: float | None = None,
) -> GripperCommandOutcome:
    """
    Send a ParallelGripperCommand goal and wait for its terminal state.

    ``position`` may be a list to send an invalid number of values. Raise
    TimeoutError if the server is unavailable or the goal does not finish; a
    goal that does not finish in time is cancelled first.
    """
    # rclpy's ActionClient is not annotated.
    if not client.wait_for_server(timeout_sec=timeout):  # type: ignore[no-untyped-call]
        raise TimeoutError('gripper action server not available')
    goal = ParallelGripperCommand.Goal()
    goal.command.position = position if isinstance(position, list) else [position]
    if velocity is not None:
        goal.command.velocity = [velocity]
    if effort is not None:
        goal.command.effort = [effort]
    deadline = time.monotonic() + timeout
    send_future = client.send_goal_async(goal)  # type: ignore[no-untyped-call]
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=timeout)
    if not send_future.done():
        raise TimeoutError('no response to the gripper goal')
    handle = send_future.result()
    if not handle.accepted:
        return GripperCommandOutcome(accepted=False)
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(
        node, result_future, timeout_sec=max(deadline - time.monotonic(), 0.1)
    )
    if not result_future.done():
        # Do not leave the goal running: cancel it and wait for the answer.
        cancel_future = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=5.0)
        raise TimeoutError('gripper goal did not finish; cancel requested')
    response = result_future.result()
    result = response.result
    return GripperCommandOutcome(
        accepted=True,
        status=response.status,
        position=float(result.state.position[0]) if result.state.position else None,
        effort=float(result.state.effort[0]) if result.state.effort else None,
        stalled=bool(result.stalled),
        reached_goal=bool(result.reached_goal),
    )

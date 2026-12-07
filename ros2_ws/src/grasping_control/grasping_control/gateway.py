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
Gripper command gateway: the supported path for commanding a simulated gripper.

The gateway offers ``/gripper/command`` (``control_msgs/action/ParallelGripperCommand``,
internal and replaceable). Each goal is validated against the gripper's
command interface and configured limits (grasping_control.validation and
grasping_control.limits) before anything is sent to the controller. A goal
that fails validation is rejected; nothing is forwarded, so the actuator does
not move. The reasons are logged and published as JSON on
``/gripper/command_rejections`` because the action has no error field.

Accepted goals are forwarded unchanged to the controller action (by default
``/gripper_controller/gripper_cmd``). Feedback, result and terminal status are
relayed; cancelling a gateway goal cancels the forwarded goal.

The controller action itself remains reachable. The gateway is the supported
path, not an access control mechanism; the bypass paths are listed in
docs/simulation/control-hardening.md.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import GripperLimits, load_limits, validate
from grasping_control.validation import ValidationResult
import rclpy
from rclpy.action.client import ActionClient
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse, ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import try_shutdown
from std_msgs.msg import String

COMMAND_ACTION = '/gripper/command'
REJECTIONS_TOPIC = '/gripper/command_rejections'
DEFAULT_CONTROLLER_ACTION = '/gripper_controller/gripper_cmd'

# action_msgs/GoalStatus terminal codes.
_SUCCEEDED, _CANCELED, _ABORTED = 4, 5, 6


def validate_goal(limits: GripperLimits, goal: ParallelGripperCommand.Goal) -> ValidationResult:
    """Validate a ParallelGripperCommand goal against ``limits``."""
    command = goal.command
    return validate(
        limits,
        position=list(command.position),
        velocity=list(command.velocity),
        effort=list(command.effort),
        name=list(command.name),
    )


class GripperCommandGateway(Node):
    """Validate gripper goals and forward accepted ones to the controller."""

    def __init__(self) -> None:
        """Read parameters, load the gripper limits and create the interfaces."""
        super().__init__('gripper_command_gateway')
        # get_logger and RcutilsLogger are not annotated.
        self._log: Any = self.get_logger()  # type: ignore[no-untyped-call]
        gripper = str(self.declare_parameter('gripper', '').value)
        limits_file = str(self.declare_parameter('limits_file', '').value)
        controller_action = str(
            self.declare_parameter('controller_action', DEFAULT_CONTROLLER_ACTION).value
        )
        all_limits = load_limits(Path(limits_file) if limits_file else None)
        if gripper not in all_limits:
            raise ValueError(f'unknown gripper {gripper!r}; choose one of {sorted(all_limits)}')
        self.limits = all_limits[gripper]
        group = ReentrantCallbackGroup()
        self._rejections = self.create_publisher(String, REJECTIONS_TOPIC, 10)
        self._controller = ActionClient(  # type: ignore[no-untyped-call]
            self, ParallelGripperCommand, controller_action, callback_group=group
        )
        # Forwarded goal handles by gateway goal id, for cancellation.
        self._forwarded: dict[bytes, object] = {}
        self._server = ActionServer(  # type: ignore[no-untyped-call]
            self,
            ParallelGripperCommand,
            COMMAND_ACTION,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group,
        )
        self._log.info(
            f'{gripper}: {COMMAND_ACTION} -> {controller_action}; '
            f'joint {self.limits.joint}, position {self.limits.position}'
        )

    def _reject(self, reason: str, errors: list[dict[str, str]]) -> None:
        self._log.warning(
            f'rejected gripper goal: {reason}: ' + '; '.join(e['message'] for e in errors)
        )
        message = String()
        message.data = json.dumps({'reason': reason, 'errors': errors})
        self._rejections.publish(message)

    def _on_goal(self, goal: ParallelGripperCommand.Goal) -> GoalResponse:
        result = validate_goal(self.limits, goal)
        if not result.accepted:
            self._reject(
                'invalid command',
                [
                    {'code': e.code.value, 'field': e.field, 'message': str(e)}
                    for e in result.errors
                ],
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        forwarded = self._forwarded.get(bytes(goal_handle.goal_id.uuid))
        if forwarded is not None:
            forwarded.cancel_goal_async()  # type: ignore[attr-defined]
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle: ServerGoalHandle) -> ParallelGripperCommand.Result:
        key = bytes(goal_handle.goal_id.uuid)
        result = ParallelGripperCommand.Result()
        if not self._controller.server_is_ready():  # type: ignore[no-untyped-call]
            self._log.error('controller action server is not available')
            goal_handle.abort()  # type: ignore[no-untyped-call]
            return result

        def relay(message: ParallelGripperCommand.Impl.FeedbackMessage) -> None:
            goal_handle.publish_feedback(message.feedback)  # type: ignore[no-untyped-call]

        # Forward exactly the validated goal.
        forwarded = await self._controller.send_goal_async(  # type: ignore[no-untyped-call]
            goal_handle.request, feedback_callback=relay
        )
        if not forwarded.accepted:
            self._log.error('controller rejected the forwarded goal')
            goal_handle.abort()  # type: ignore[no-untyped-call]
            return result
        self._forwarded[key] = forwarded
        try:
            if goal_handle.is_cancel_requested:
                forwarded.cancel_goal_async()
            response = await forwarded.get_result_async()
        finally:
            del self._forwarded[key]
        result = response.result
        if response.status == _SUCCEEDED:
            goal_handle.succeed()  # type: ignore[no-untyped-call]
        elif response.status == _CANCELED and goal_handle.is_cancel_requested:
            goal_handle.canceled()  # type: ignore[no-untyped-call]
        else:
            goal_handle.abort()  # type: ignore[no-untyped-call]
        return result


def main(args: list[str] | None = None) -> None:
    """Run the gateway until shutdown."""
    rclpy.init(args=args)
    try:
        node = GripperCommandGateway()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try_shutdown()

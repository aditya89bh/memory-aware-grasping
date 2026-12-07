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

A goal is also rejected while the gripper is not ready
(grasping_control.readiness): the controller's action server is unavailable,
controller_manager does not report the controller as active, or joint states
are stale. Readiness is polled; ``/gripper/ready`` (std_srvs/Trigger) reports
the current assessment.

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
import time
from typing import Any

from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers
from grasping_control.limits import GripperLimits, load_limits, validate
from grasping_control.readiness import assess, Observations, ReadinessIssue, ReadinessLimits
from grasping_control.validation import ValidationResult
import rclpy
from rclpy.action.client import ActionClient
from rclpy.action.server import ActionServer, CancelResponse, GoalResponse, ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

COMMAND_ACTION = '/gripper/command'
REJECTIONS_TOPIC = '/gripper/command_rejections'
READY_SERVICE = '/gripper/ready'
STATUS_PERIOD = 0.2  # s between controller status requests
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
        self._controller_name = str(
            self.declare_parameter('controller_name', 'gripper_controller').value
        )
        controller_manager = str(
            self.declare_parameter('controller_manager', '/controller_manager').value
        )
        self._readiness_limits = ReadinessLimits(
            controller_status_timeout=float(
                self.declare_parameter('controller_status_timeout', 1.0).value
            ),
            joint_state_timeout=float(self.declare_parameter('joint_state_timeout', 0.5).value),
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
        # Readiness observations (monotonic times; None until first observed).
        self._joint_state_time: float | None = None
        self._status_time: float | None = None
        self._controller_state: str | None = None
        self._status_pending = False
        self._last_issues: list[str] | None = None
        self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            qos_profile_sensor_data,
            callback_group=group,
        )
        self._list_controllers = self.create_client(
            ListControllers, f'{controller_manager}/list_controllers', callback_group=group
        )
        self.create_timer(STATUS_PERIOD, self._poll_status, callback_group=group)
        self.create_service(Trigger, READY_SERVICE, self._on_ready, callback_group=group)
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

    def _on_joint_state(self, _message: JointState) -> None:
        self._joint_state_time = time.monotonic()

    def _poll_status(self) -> None:
        if not self._status_pending and self._list_controllers.service_is_ready():
            self._status_pending = True
            future = self._list_controllers.call_async(ListControllers.Request())
            future.add_done_callback(self._on_status)  # type: ignore[no-untyped-call]
        self._log_readiness_change()

    def _on_status(self, future: Any) -> None:  # noqa: ANN401 (rclpy Future is untyped)
        self._status_pending = False
        response = future.result()
        if response is None:
            return
        states = {controller.name: controller.state for controller in response.controller}
        self._controller_state = states.get(self._controller_name)
        self._status_time = time.monotonic()

    def readiness_issues(self) -> list[ReadinessIssue]:
        """Return why the gripper is not ready now (empty if ready)."""
        server_ready = bool(self._controller.server_is_ready())  # type: ignore[no-untyped-call]
        now = time.monotonic()
        observations = Observations(
            action_server_ready=server_ready,
            controller_state=self._controller_state,
            controller_status_age=None if self._status_time is None else now - self._status_time,
            joint_state_age=None
            if self._joint_state_time is None
            else now - self._joint_state_time,
        )
        return assess(observations, self._controller_name, self._readiness_limits)

    def _log_readiness_change(self) -> None:
        # Log transitions only: when the set of issue codes changes.
        issues = self.readiness_issues()
        codes = [issue.code for issue in issues]
        if codes != self._last_issues:
            if issues:
                self._log.warning('gripper not ready: ' + '; '.join(map(str, issues)))
            else:
                self._log.info('gripper ready')
            self._last_issues = codes

    def _on_ready(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        issues = self.readiness_issues()
        response.success = not issues
        response.message = '; '.join(str(issue) for issue in issues) or 'ready'
        return response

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
        issues = self.readiness_issues()
        if issues:
            self._reject(
                'not ready',
                [{'code': i.code, 'field': '', 'message': str(i)} for i in issues],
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

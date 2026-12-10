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
ROS 2 implementations of the session's transport and observation source.

Reuses the gateway's interfaces only: the ``/gripper/command`` action
(control_msgs/ParallelGripperCommand, asynchronous goals), ``/gripper/ready``
(std_srvs/Trigger), ``/gripper/command_outcomes`` (the gateway's outcome per
goal, joined by goal ID), ``/gripper/adjust_effort``
(grasping_interfaces/AdjustEffort, the only custom interface) and
``/joint_states``.

Nothing here blocks an executor callback: goals, results, cancellation and
readiness are futures with done callbacks, and the session's deadlines are
checked from a timer (``bind_session``). Validation, limits, effort
clamping and the execution timeout stay in the gateway; its execution
timeout is a node parameter, not a per-goal setting.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
import json
import time

from grasping_control.adapters.common import JointSample, NativeCommand
from grasping_control.adapters.gateway_client import COMMAND_ACTION, GatewayClient
from grasping_control.adjustment import (
    ADJUST_SERVICE,
    EffortAdjustmentRequest,
    EffortAdjustmentResult,
)
from grasping_control.application.effort import failure
from grasping_control.application.session import (
    GatewayResponse,
    GoalCallbacks,
    GripperSession,
)
from grasping_interfaces.srv import AdjustEffort
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.timer import Timer
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

READY_SERVICE = '/gripper/ready'
OUTCOMES_TOPIC = '/gripper/command_outcomes'
JOINT_STATES_TOPIC = '/joint_states'


@dataclass
class _Goal:
    """One goal in flight: its callbacks and, once accepted, its handle."""

    callbacks: GoalCallbacks
    handle: object | None = None  # rclpy ClientGoalHandle
    key: str = ''  # goal ID (hex)
    cancel_pending: bool = False  # cancel requested before acceptance
    response: GatewayResponse | None = None  # result waiting for its outcome
    waited: float = 0.0  # monotonic time the result arrived
    done: bool = False


@dataclass
class GatewayTransport:
    """
    ``CommandTransport`` over the gateway's action (asynchronous, non-blocking).

    Readiness is polled from ``/gripper/ready`` every ``ready_period_s``;
    an answer older than ``ready_max_age_s`` is not trusted, and a request
    unanswered for that long is abandoned and sent again (a request can be
    lost, for example when it reaches a gateway that is being restarted). A result waits
    up to ``outcome_grace_s`` for its outcome message, then is delivered
    without it (the classifier treats a missing outcome conservatively); it
    is stamped on arrival with ``clock``, which must be the session's
    monotonic clock, so the wait never makes a result late. The action,
    service and topic names default to the gateway's and can be changed
    (for example into a namespace).
    """

    node: Node
    ready_period_s: float = 0.5
    ready_max_age_s: float = 1.5
    outcome_grace_s: float = 0.5
    clock: Callable[[], float] = time.monotonic
    command_action: str = COMMAND_ACTION
    ready_service: str = READY_SERVICE
    outcomes_topic: str = OUTCOMES_TOPIC
    adjust_service: str = ADJUST_SERVICE
    _client: GatewayClient = field(init=False)
    _goals: dict[str, _Goal] = field(init=False, default_factory=dict)
    _pending: list[_Goal] = field(init=False, default_factory=list)
    _outcomes: dict[str, dict[str, object]] = field(init=False, default_factory=dict)
    _ready: tuple[float, bool, str] | None = field(init=False, default=None)
    _ready_inflight: Future | None = field(init=False, default=None)
    _ready_sent: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        """Create the action client, readiness client and outcome subscription."""
        self._client = GatewayClient(self.node, self.command_action)
        self._trigger = self.node.create_client(Trigger, self.ready_service)
        self._adjust = self.node.create_client(AdjustEffort, self.adjust_service)
        self.node.create_subscription(String, self.outcomes_topic, self._on_outcome, 10)
        self._timers: list[Timer] = [
            self.node.create_timer(self.ready_period_s, self._poll_ready),
            self.node.create_timer(0.05, self._release_results),
        ]

    # -- readiness ------------------------------------------------------------

    def readiness(self) -> str:
        """Return why the gateway cannot take a goal now ('' if it can)."""
        if not self._client.server_ready():
            return 'gateway action server not available'
        if self._ready is None:
            return 'gateway readiness not yet known'
        stamp, ready, message = self._ready
        if time.monotonic() - stamp > self.ready_max_age_s:
            return 'gateway readiness answer is stale'
        return '' if ready else message

    def _poll_ready(self) -> None:
        inflight = self._ready_inflight
        if inflight is not None:
            if time.monotonic() - self._ready_sent <= self.ready_max_age_s:
                return
            # Unanswered for too long: lost; stop waiting for it and ask again.
            self._trigger.remove_pending_request(inflight)
            self._ready_inflight = None
        if not self._trigger.service_is_ready():
            return
        future = self._trigger.call_async(Trigger.Request())
        self._ready_inflight = future
        self._ready_sent = time.monotonic()
        future.add_done_callback(self._on_ready)  # type: ignore[no-untyped-call]

    def _on_ready(self, future: Future) -> None:
        if future is self._ready_inflight:
            self._ready_inflight = None
        if future.cancelled():  # type: ignore[no-untyped-call]
            return
        response = future.result()  # type: ignore[no-untyped-call]
        if response is not None:
            self._ready = (time.monotonic(), bool(response.success), str(response.message))

    # -- goals ------------------------------------------------------------------

    def dispatch(self, command: NativeCommand, callbacks: GoalCallbacks) -> GatewayTicket:
        """Send ``command`` asynchronously; return its ticket at once."""
        goal = _Goal(callbacks)
        self._pending.append(goal)
        future = self._client.send(command)
        respond = lambda f: self._on_goal_response(goal, f)  # noqa: E731
        future.add_done_callback(respond)  # type: ignore[no-untyped-call]
        return GatewayTicket(self, goal)

    def _on_goal_response(self, goal: _Goal, future: Future) -> None:
        self._pending.remove(goal)
        try:
            handle = future.result()  # type: ignore[no-untyped-call]
        except Exception as error:
            self._fail(goal, f'goal request failed: {error}')
            return
        if handle is None or not handle.accepted:
            goal.done = True
            goal.callbacks.rejected('rejected by the gateway (see /gripper/command_rejections)')
            return
        goal.handle = handle
        goal.key = bytes(handle.goal_id.uuid).hex()
        self._goals[goal.key] = goal
        goal.callbacks.accepted()
        handle.get_result_async().add_done_callback(lambda f: self._on_result(goal, f))
        if goal.cancel_pending:
            self.cancel(goal)

    def _on_result(self, goal: _Goal, future: Future) -> None:
        try:
            wrapped = future.result()  # type: ignore[no-untyped-call]
        except Exception as error:
            self._fail(goal, f'result request failed: {error}')
            return
        if wrapped is None:
            self._fail(goal, 'no result')
            return
        result = wrapped.result
        position = result.state.position[0] if len(result.state.position) else None
        goal.waited = self.clock()
        goal.response = GatewayResponse(
            int(wrapped.status),
            bool(result.reached_goal),
            bool(result.stalled),
            position,
            received=goal.waited,
        )
        self._release_results()

    def _on_outcome(self, message: String) -> None:
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if isinstance(report, dict) and isinstance(report.get('goal_id'), str):
            self._outcomes[report['goal_id']] = report
            self._release_results()

    def _release_results(self) -> None:
        now = self.clock()
        for key, goal in list(self._goals.items()):
            if goal.response is None or goal.done:
                continue
            report = self._outcomes.pop(key, None)
            if report is None and now - goal.waited < self.outcome_grace_s:
                continue
            response = goal.response
            if report is not None:
                response = GatewayResponse(
                    response.action_status,
                    response.reached_goal,
                    response.stalled,
                    response.position,
                    str(report.get('outcome')),
                    str(report.get('detail') or ''),
                    response.received,
                )
            goal.done = True
            del self._goals[key]
            goal.callbacks.finished(response)

    def _fail(self, goal: _Goal, reason: str) -> None:
        if goal.done:
            return
        goal.done = True
        self._goals.pop(goal.key, None)
        goal.callbacks.failed(reason)

    # -- effort adjustment -------------------------------------------------------

    def adjust(
        self,
        request: EffortAdjustmentRequest,
        done: Callable[[EffortAdjustmentResult], None],
    ) -> None:
        """Send an effort adjustment (``EffortTransport``); answer through ``done``."""
        if not self._adjust.service_is_ready():
            done(failure(request, f'{self.adjust_service} is not available'))
            return
        future = self._adjust.call_async(request.to_message(AdjustEffort.Request()))

        def answered(f: Future) -> None:
            try:
                response = f.result()  # type: ignore[no-untyped-call]
            except Exception as error:
                done(failure(request, f'adjustment request failed: {error}'))
                return
            if response is None:
                done(failure(request, 'no answer to the adjustment'))
                return
            done(
                EffortAdjustmentResult.from_message(request.adjustment_id, response, request.unit)
            )

        future.add_done_callback(answered)  # type: ignore[no-untyped-call]

    # -- cancellation -----------------------------------------------------------

    def cancel(self, goal: _Goal) -> None:
        """Request cancellation (sent once the goal is accepted)."""
        if goal.done:
            return
        if goal.handle is None:
            goal.cancel_pending = True
            return
        future = goal.handle.cancel_goal_async()  # type: ignore[attr-defined]
        future.add_done_callback(lambda f: self._on_cancel(goal, f))

    def _on_cancel(self, goal: _Goal, future: Future) -> None:
        try:
            response = future.result()  # type: ignore[no-untyped-call]
        except Exception:
            goal.callbacks.cancel_response(False)
            return
        acknowledged = response is not None and len(response.goals_canceling) > 0
        goal.callbacks.cancel_response(acknowledged)


@dataclass
class GatewayTicket:
    """A dispatched goal (``GoalTicket``)."""

    @property
    def goal_id(self) -> str:
        """Return the gateway goal id (hex) once accepted, '' before."""
        return self.goal.key

    transport: GatewayTransport
    goal: _Goal

    def cancel(self) -> None:
        """Request cancellation of the goal."""
        self.transport.cancel(self.goal)


class JointStateSource:
    """``ObservationSource`` from ``/joint_states`` and the node's clock."""

    def __init__(self, node: Node, topic: str = JOINT_STATES_TOPIC) -> None:
        """Subscribe to ``topic`` (sensor-data QoS)."""
        self._node = node
        self._latest: JointSample | None = None
        node.create_subscription(JointState, topic, self._on_joint_state, qos_profile_sensor_data)

    def _on_joint_state(self, message: JointState) -> None:
        self._latest = JointSample.from_message(message)

    def latest(self) -> JointSample | None:
        """Return the last joint state, stamped by its header."""
        return self._latest

    def now(self) -> float:
        """Return the node's clock (simulation time when use_sim_time is set)."""
        return float(self._node.get_clock().now().nanoseconds) * 1e-9


def bind_session(node: Node, session: GripperSession, period_s: float = 0.05) -> Timer:
    """Check ``session``'s deadlines every ``period_s`` from a timer on ``node``."""
    return node.create_timer(period_s, session.poll)

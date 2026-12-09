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
EXPERIMENTAL bounded effort adjustment during a grasp (assignment 04A). Not supported.

Not a gripper operation: no application component, session or gateway
interface uses it, and grasping_control's test_observation_boundary lists it
with the evaluator modules. It exists to measure whether the effort limit
can be changed while the fingers hold an object, without a new trajectory;
see docs/architecture/adaptive-sensing-foundation-results.md. It gives no
physical safety guarantee.

With ``actuation:=force_pid`` the effort limit is the output clamp of
mujoco_ros2_control's position PID (``u_clamp_max`` / ``u_clamp_min`` of
``pid_gains.position.<joint>``), which the gateway sets before each goal's
trajectory (docs/simulation/effort-control-design.md). ``adjust`` sets the
same parameters directly, leaving the active trajectory and its reference
untouched, so the integral and proportional terms carry on and only the
clamp changes. It is bounded: an effort outside the gripper's configured
range, or a change larger than ``max_step``, is refused, never clipped.

It bypasses the gateway's command arbitration: the gateway does not know
the limit changed, and its next goal sets its own. A supported version
would have to be a gateway operation. The servo actuation has no effort
input and cannot be adjusted.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node

PARAMETERS_NODE = '/mujoco_ros2_control_node'


@dataclass(frozen=True)
class AdjustResult:
    """The outcome of one adjustment request."""

    ok: bool
    requested_wall_s: float  # time.monotonic() when the request was sent (or refused)
    answered_wall_s: float
    message: str


def clamp_parameters(joint: str, effort: float) -> list[Parameter]:
    """Return the PID output clamp parameters that limit ``joint`` to ``effort``."""
    return [
        Parameter(
            name=f'pid_gains.position.{joint}.{name}',
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value),
        )
        for name, value in (('u_clamp_max', effort), ('u_clamp_min', -effort))
    ]


def check_bounds(
    effort: float, low: float, high: float, current: float | None, max_step: float | None
) -> str:
    """Return why ``effort`` is refused, or ''."""
    if not math.isfinite(effort) or not low <= effort <= high:
        return f'effort {effort} outside [{low}, {high}]'
    if max_step is not None and current is not None and abs(effort - current) > max_step:
        return f'change {abs(effort - current):g} from {current:g} exceeds the step {max_step:g}'
    return ''


class EffortAdjust:
    """Experimental effort-limit adjustment (see the module docstring)."""

    def __init__(
        self,
        node: Node,
        joint: str,
        low: float,
        high: float,
        max_step: float | None = None,
        spin: bool = True,
    ) -> None:
        """Adjust ``joint``'s limit within [low, high] by at most ``max_step`` per call."""
        self._node = node
        self._joint = joint
        self._low, self._high, self._max_step = low, high, max_step
        self._spin = spin
        self.current: float | None = None  # the last limit this object set
        self._client = node.create_client(SetParameters, f'{PARAMETERS_NODE}/set_parameters')

    def adjust(self, effort: float, timeout: float = 2.0) -> AdjustResult:
        """Set the effort limit to ``effort`` if within bounds."""
        sent = time.monotonic()
        refused = check_bounds(effort, self._low, self._high, self.current, self._max_step)
        if refused:
            return AdjustResult(False, sent, sent, refused)
        if not self._client.wait_for_service(timeout_sec=timeout):
            return AdjustResult(False, sent, time.monotonic(), 'parameter service not available')
        request = SetParameters.Request(parameters=clamp_parameters(self._joint, effort))
        future = self._client.call_async(request)
        deadline = sent + timeout
        while not future.done() and time.monotonic() < deadline:  # type: ignore[no-untyped-call]
            if self._spin:
                rclpy.spin_once(self._node, timeout_sec=0.005)
            else:
                time.sleep(0.001)
        answered = time.monotonic()
        if not future.done():  # type: ignore[no-untyped-call]
            return AdjustResult(False, sent, answered, 'no answer')
        response = future.result()  # type: ignore[no-untyped-call]
        assert isinstance(response, SetParameters.Response)
        reasons = [r.reason for r in response.results if not r.successful]
        if reasons or not response.results:
            return AdjustResult(False, sent, answered, '; '.join(reasons) or 'no result')
        self.current = effort
        return AdjustResult(True, sent, answered, '')

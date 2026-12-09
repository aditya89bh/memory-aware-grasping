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
EXPERIMENTAL controller-level stop prototype (assignment 03D). Not supported.

Not a gripper operation: no application component, session or gateway
interface uses this module (grasping_control's test_observation_boundary
lists it with the evaluator modules). It exists to measure whether a stop
inside the control loop is feasible; see
docs/architecture/experimental-methodology-hardening-results.md. It gives
no physical safety guarantee.

The simulation must be launched with ``actuation:=force_pid`` and
``experimental_stop:=true`` (simulation.launch.py), which loads
``gripper_stop_controller`` (position_controllers/JointGroupPositionController,
config/<gripper>/stop_controller.yaml) inactive. ``stop`` then switches,
strictly and in one controller-manager cycle, from ``gripper_controller``
(joint_trajectory_controller) to ``gripper_stop_controller``:

- joint_trajectory_controller's on_deactivate aborts its active goal and
  leaves its last reference in the position command interface;
- the stop controller writes nothing until it receives a command, so that
  reference stays commanded and mujoco_ros2_control's position PID (not
  reset by the switch) keeps tracking it with the effort limit in force.

The reference is captured at the controller-manager cycle boundary (the
trajectory controller's last update), not at the measured position: in
free motion the joint stops where the reference was, not where it is; in
contact the reference may lie beyond the contact and the grip force stays.
``resume`` switches back; joint_trajectory_controller then holds the
measured position (set_last_command_interface_value_as_state_on_activation:
false). The servo actuation cannot be stopped this way: its
parallel_gripper_controller sends the goal position to the MuJoCo servo
directly, with no ramp to interrupt.
"""

from __future__ import annotations

from dataclasses import dataclass
import time

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
import rclpy
from rclpy.node import Node

TRAJECTORY_CONTROLLER = 'gripper_controller'
STOP_CONTROLLER = 'gripper_stop_controller'
SWITCH_SERVICE = '/controller_manager/switch_controller'
LIST_SERVICE = '/controller_manager/list_controllers'


@dataclass(frozen=True)
class SwitchResult:
    """The controller manager's answer to one switch."""

    ok: bool
    requested_wall_s: float  # time.monotonic() when the request was sent
    answered_wall_s: float  # time.monotonic() when the answer arrived
    message: str


class ControllerStop:
    """Experimental stop by controller switch (see the module docstring)."""

    def __init__(self, node: Node, spin: bool = True) -> None:
        """Create the switch client on ``node`` (spun here if ``spin``)."""
        self._node = node
        self._spin = spin
        self._client = node.create_client(SwitchController, SWITCH_SERVICE)
        self._list = node.create_client(ListControllers, LIST_SERVICE)

    def _await(self, future: object, deadline: float) -> bool:
        while not future.done() and time.monotonic() < deadline:  # type: ignore[attr-defined]
            if self._spin:
                rclpy.spin_once(self._node, timeout_sec=0.005)
            else:
                time.sleep(0.001)
        return bool(future.done())  # type: ignore[attr-defined]

    def wait_loaded(self, timeout: float = 60.0) -> None:
        """Wait until the stop controller is loaded (its spawner runs in parallel)."""
        deadline = time.monotonic() + timeout
        if not self._list.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'{LIST_SERVICE} not available')
        while time.monotonic() < deadline:
            future = self._list.call_async(ListControllers.Request())
            if self._await(future, deadline):
                response = future.result()  # type: ignore[no-untyped-call]
                assert isinstance(response, ListControllers.Response)
                states = {c.name: c.state for c in response.controller}
                if states.get(STOP_CONTROLLER) == 'inactive':
                    return
            time.sleep(0.2)
        raise TimeoutError(f'{STOP_CONTROLLER} not loaded within {timeout} s')

    def _switch(self, activate: str, deactivate: str, timeout: float) -> SwitchResult:
        if not self._client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'{SWITCH_SERVICE} not available')
        request = SwitchController.Request(
            activate_controllers=[activate],
            deactivate_controllers=[deactivate],
            strictness=SwitchController.Request.STRICT,
            activate_asap=True,
            timeout=Duration(sec=int(timeout), nanosec=0),
        )
        sent = time.monotonic()
        future = self._client.call_async(request)
        deadline = sent + timeout
        while not future.done() and time.monotonic() < deadline:  # type: ignore[no-untyped-call]
            if self._spin:
                rclpy.spin_once(self._node, timeout_sec=0.005)
            else:
                time.sleep(0.001)
        answered = time.monotonic()
        if not future.done():  # type: ignore[no-untyped-call]
            return SwitchResult(False, sent, answered, 'no answer')
        response = future.result()  # type: ignore[no-untyped-call]
        assert isinstance(response, SwitchController.Response)
        return SwitchResult(bool(response.ok), sent, answered, str(response.message))

    def stop(self, timeout: float = 5.0) -> SwitchResult:
        """Replace the trajectory controller by the stop controller."""
        return self._switch(STOP_CONTROLLER, TRAJECTORY_CONTROLLER, timeout)

    def resume(self, timeout: float = 5.0) -> SwitchResult:
        """Give the joint back to the trajectory controller (holds the measured position)."""
        return self._switch(TRAJECTORY_CONTROLLER, STOP_CONTROLLER, timeout)

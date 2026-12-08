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
What the fingers do when the gripper controller is deactivated (force_pid).

Background (docs/simulation/controller-deactivation.md): when
joint_trajectory_controller releases the position interface,
mujoco_ros2_control 0.1.4 stops running the position PID and stops writing
the actuator's control, so the **last PID output stays applied as a constant
force**. The PID's internal state is not reset.

For each gripper, with ``cylinder_d50`` at the grasp point, this test checks:

- deactivated at rest, the fingers do not drift;
- deactivated during a motion, the fingers keep moving under the frozen
  force (upstream behaviour, documented, not fixed here) and stop at the
  object;
- on reactivation the controller holds the **measured** position
  (``set_last_command_interface_value_as_state_on_activation: false``): the
  fingers do not move back to the reference left from before;
- deactivated during a grasp, the squeeze is kept, and after reactivation
  the grasp force stays above a quarter of the effort limit (it dips and
  recovers; no release);
- while the controller is inactive, the gateway refuses goals and nothing
  moves.

The test reads ``/evaluator/mujoco_actuators_states`` as an evaluator.
"""

from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from controller_manager_msgs.srv import SwitchController
from grasping_control.ros_testing import send_command, wait_at_rest, wait_for_gateway_ready
from grasping_simulation import observations
from grasping_simulation.ros_testing import call_service, JointStateMonitor, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from sensor_msgs.msg import JointState

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 20.0
JOINT = {'franka_hand': 'finger_joint1', 'robotiq_2f85': 'left_driver_joint'}
OPEN = {'franka_hand': 0.04, 'robotiq_2f85': 0.0}
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
SLOW = {'franka_hand': 0.01, 'robotiq_2f85': 0.2}  # m/s, rad/s
EFFORT = {'franka_hand': 20.0, 'robotiq_2f85': 5.0}  # the defaults
# Stop on cylinder_d50 (speed-control-design.md): Franka 24.5 mm, Robotiq 0.35 rad.
CONTACT = {'franka_hand': 0.0245, 'robotiq_2f85': 0.35}
STILL = {'franka_hand': 2e-4, 'robotiq_2f85': 2e-3}  # m or rad
ACTUATOR_SHARE = 0.5  # the evaluator topic reports the joint's share (tendon 0.5)


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'object': 'cylinder_d50'}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestControllerDeactivation(unittest.TestCase):
    """Deactivation and reactivation of the force_pid gripper controller."""

    node: Node
    gateway: ActionClient
    joints: JointStateMonitor
    forces: dict[str, float]
    switch_client: Client

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_controller_deactivation')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.joints = JointStateMonitor(cls.node)
        cls.forces = {}
        topic = f'{observations.EVALUATOR_NAMESPACE}/mujoco_actuators_states'
        cls.node.create_subscription(JointState, topic, cls._on_actuators, 10)
        cls.switch_client = cls.node.create_client(
            SwitchController, '/controller_manager/switch_controller'
        )
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_actuators(cls, message: JointState) -> None:
        cls.forces.update(zip(message.name, message.effort, strict=False))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    # Helpers -------------------------------------------------------------

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
        )
        response = call_service(self.node, self.switch_client, request, 10.0)
        assert isinstance(response, SwitchController.Response)
        self.assertTrue(response.ok)

    def _deactivate(self) -> None:
        self._switch([], ['gripper_controller'])

    def _reactivate(self) -> None:
        self._switch(['gripper_controller'], [])
        wait_for_gateway_ready(self.node, timeout=10.0)

    def _position(self, system: str) -> float:
        position = self.joints.position(JOINT[system])
        assert position is not None
        return position

    def _force(self, system: str) -> float:
        """Return the actuator force magnitude (effort unit) from the evaluator topic."""
        share = self.forces.get(JOINT[system])
        assert share is not None, 'no evaluator data'
        return abs(share) / ACTUATOR_SHARE

    def _track(self, system: str, seconds: float) -> list[tuple[float, float]]:
        """Return (position, force) samples over ``seconds``."""
        samples = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            samples.append((self._position(system), self._force(system)))
        return samples

    def _rest(self, system: str) -> float:
        return wait_at_rest(self.node, self.joints, JOINT[system], STILL[system] / 2)

    def _move(self, system: str, target: float) -> None:
        outcome = send_command(self.node, self.gateway, target, GOAL_TIMEOUT)
        self.assertTrue(outcome.accepted)
        self._rest(system)

    # Tests ---------------------------------------------------------------

    def test_at_rest_no_drift(self, system: str) -> None:
        middle = (OPEN[system] + CONTACT[system]) / 2  # free space, short of the object
        self._move(system, OPEN[system])
        self._move(system, middle)
        spin_until(self.node, lambda: False, 1.5)  # the Robotiq linkage settles slowly
        before = self._position(system)
        self._deactivate()
        try:
            samples = self._track(system, 2.0)
            for position, _ in samples:
                self.assertAlmostEqual(position, before, delta=STILL[system])
        finally:
            self._reactivate()
        after = self._track(system, 1.0)
        self.assertAlmostEqual(after[-1][0], before, delta=STILL[system])

    def test_no_return_to_a_stale_reference(self, system: str) -> None:
        self._move(system, OPEN[system])
        future = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
            ParallelGripperCommand.Goal(
                command=JointState(position=[CLOSED[system]], velocity=[SLOW[system]])
            )
        )
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.result().accepted)
        spin_until(self.node, lambda: False, 0.8)
        self._deactivate()
        try:
            at_deactivation = self._position(system)
            # Upstream: the frozen PID output keeps driving the fingers until
            # the object or a force balance (the Robotiq's spring links, which
            # it approaches slowly) stops them.
            stopped = wait_at_rest(
                self.node, self.joints, JOINT[system], STILL[system], timeout=15.0
            )
            self.assertGreater(abs(stopped - at_deactivation), 5 * STILL[system])
            # The gateway's goal ended (the controller aborted it), and new
            # goals are refused without motion.
            refused = self.gateway.send_goal_async(  # type: ignore[no-untyped-call]
                ParallelGripperCommand.Goal(command=JointState(position=[OPEN[system]]))
            )
            rclpy.spin_until_future_complete(self.node, refused, timeout_sec=5.0)
            self.assertFalse(refused.result().accepted)
            spin_until(self.node, lambda: False, 0.5)
            self.assertAlmostEqual(self._position(system), stopped, delta=STILL[system])
        finally:
            self._reactivate()
        # Reactivated: the controller holds where the fingers are, instead of
        # moving them back to the reference from before the deactivation.
        for position, _ in self._track(system, 2.0):
            self.assertAlmostEqual(position, stopped, delta=5 * STILL[system])
        self._move(system, OPEN[system])

    def test_grasp_is_kept(self, system: str) -> None:
        self._move(system, OPEN[system])
        self._move(system, CLOSED[system])
        spin_until(self.node, lambda: False, 1.0)
        grasped = self._position(system)
        self.assertAlmostEqual(self._force(system), EFFORT[system], delta=0.05 * EFFORT[system])
        self._deactivate()
        try:
            for position, force in self._track(system, 2.0):
                self.assertAlmostEqual(position, grasped, delta=STILL[system])
                self.assertAlmostEqual(force, EFFORT[system], delta=0.05 * EFFORT[system])
        finally:
            self._reactivate()
        samples = self._track(system, 3.0)
        # The squeeze dips and recovers (measured: Franka to 57 %, Robotiq to
        # 81 % of the effort); the fingers stay on the object.
        for position, force in samples:
            self.assertAlmostEqual(position, grasped, delta=5 * STILL[system])
            self.assertGreater(force, 0.25 * EFFORT[system])
        self._move(system, OPEN[system])

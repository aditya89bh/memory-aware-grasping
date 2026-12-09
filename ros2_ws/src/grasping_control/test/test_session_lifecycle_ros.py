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
The session's lifecycle and recovery on the running ROS 2 simulation.

With gripper_control.launch.py (force_pid, the trajectory backend) and
``cylinder_d50`` at the grasp point, an application node that uses only
``GripperSession`` (``/gripper/command``, ``/gripper/ready``,
``/gripper/command_outcomes``, ``/joint_states``, ``/clock``) checks:

- unsupported (hold, stop) and invalid commands are refused and nothing
  moves;
- one command at a time: a second is refused, never a preemption; repeated
  commands each complete; cancelling a finished command does nothing;
- the execution deadline cancels the goal, the fingers are verified
  stationary and the session is idle again;
- cancellation during a motion, and during a loaded grasp: the fingers hold
  the measured position and do not open; only an explicit release opens;
- a late acceptance is never on time;
- with the controller inactive, commands are refused and nothing moves;
- a command left unresolved requires explicit recovery, which waits for
  verified stationary fingers;
- stale or missing application feedback refuses commands;
- when an application vanishes mid-command, the gateway still ends the goal
  within its own execution timeout.

The test's operator node switches the controller (as an operator would);
nothing here reads evaluator data.
"""

from collections.abc import Callable
import json
from pathlib import Path
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from grasping_control.application.deadlines import CommandBudget
from grasping_control.application.grippers import create_session
from grasping_control.application.protocol import (
    BusyError,
    CommandHandle,
    GripEngagedError,
    InvalidCommandError,
    NotReadyError,
    OperationRefusedError,
    RecoveryRequiredError,
    UnsupportedOperationError,
)
from grasping_control.application.records import (
    CommandResult,
    ExecutionStatus,
    MotionDisposition,
    NativeParameter,
)
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.session import GripperSession
from grasping_control.application.state import SessionState
from grasping_control.capabilities import load_capabilities
from grasping_control.ros_testing import wait_for_gateway_ready
from grasping_simulation.ros_testing import call_service, spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.client import Client
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.publisher import Publisher
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]
SLOW = {
    'franka_hand': NativeParameter(0.01, 'm/s', 'finger_reference_speed'),
    'robotiq_2f85': NativeParameter(0.2, 'rad/s', 'driver_reference_speed'),
}
# The grippers' minimum speeds (config/grippers.yaml): a motion that is
# still running however long the test waits for the UNKNOWN result (Franka
# 2.5 s to FREE, about twice the SLOW motion).
SLOWEST = {
    'franka_hand': NativeParameter(0.005, 'm/s', 'finger_reference_speed'),
    'robotiq_2f85': NativeParameter(0.1, 'rad/s', 'driver_reference_speed'),
}
JOINTS = {
    'franka_hand': ('finger_joint1', 'finger_joint2'),
    'robotiq_2f85': ('left_driver_joint',),
}
FREE = 0.055  # m: an aperture short of cylinder_d50, reached through free space
STILL = 0.0005  # m: aperture change allowed while still


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system', ['franka_hand', 'robotiq_2f85']
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str) -> launch.LaunchDescription:
    arguments = {'system': system, 'object': 'cylinder_d50', 'actuation': 'force_pid'}
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'), launch_arguments=arguments.items()
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestSessionLifecycle(unittest.TestCase):
    """Lifecycle and recovery of a GripperSession on the simulation."""

    operator: Node  # switches the controller; collects gateway outcomes
    application: Node
    session: GripperSession
    late: GripperSession  # acceptance budget shorter than any real acceptance
    hasty: GripperSession  # terminal-response bound shorter than a slow motion
    blind: GripperSession  # observes a topic the test controls
    transport: GatewayTransport
    blind_publisher: Publisher
    outcomes: list[dict[str, object]]
    switch: Client
    executor: SingleThreadedExecutor
    gripper: str

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.operator = rclpy.create_node('lifecycle_operator')
        cls.switch = cls.operator.create_client(
            SwitchController, '/controller_manager/switch_controller'
        )
        cls.outcomes = []
        cls.operator.create_subscription(String, '/gripper/command_outcomes', cls._on_outcome, 10)
        wait_for_gateway_ready(cls.operator, timeout=60.0)
        cls.application = rclpy.create_node(
            'lifecycle_application', parameter_overrides=[SIM_TIME]
        )
        cls.transport = GatewayTransport(cls.application)
        source = JointStateSource(cls.application)
        blind_source = JointStateSource(cls.application, '/lifecycle_test/joint_states')
        cls.blind_publisher = cls.application.create_publisher(
            JointState, '/lifecycle_test/joint_states', 10
        )
        catalog = load_capabilities()
        cls.gripper = ''
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.application)
        threading.Thread(target=cls.executor.spin, daemon=True).start()
        # Which gripper is running: its joints appear on /joint_states.
        deadline = time.monotonic() + 20.0
        while not cls.gripper:
            sample = source.latest()
            if sample is not None:
                cls.gripper = 'franka_hand' if 'finger_joint1' in sample.names else 'robotiq_2f85'
            assert time.monotonic() < deadline, 'no joint states'
            time.sleep(0.05)

        def make(source_: JointStateSource, budget: CommandBudget | None = None) -> GripperSession:
            return create_session(
                catalog, cls.gripper, 'trajectory', cls.transport, source_, budget=budget
            )

        cls.session = make(source)
        cls.late = make(source, CommandBudget(acceptance_s=1e-4))
        cls.hasty = make(source, CommandBudget(gateway_execution_s=0.2, response_margin_s=0.1))
        cls.blind = make(blind_source)
        for session in (cls.session, cls.late, cls.hasty, cls.blind):
            bind_session(cls.application, session)
        cls._wait_for(lambda: not cls.transport.readiness(), 20.0, 'gateway readiness')

    @classmethod
    def _on_outcome(cls, message: String) -> None:
        cls.outcomes.append(json.loads(message.data))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.executor.shutdown(timeout_sec=1.0)
        cls.application.destroy_node()  # type: ignore[no-untyped-call]
        cls.operator.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    # Helpers -------------------------------------------------------------

    @staticmethod
    def _wait_for(predicate: Callable[[], bool], timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < deadline, f'timed out waiting for {what}'
            time.sleep(0.02)

    def _result(self, handle: CommandHandle, timeout: float = 15.0) -> CommandResult:
        self._wait_for(handle.done, timeout, f'{handle.operation.value} to end')
        result = handle.result()
        assert result is not None
        return result

    def _aperture(self) -> float:
        reading = self.session.get_observations().observation['aperture']
        self.assertTrue(reading.current, reading)
        assert reading.value is not None
        return reading.value

    def _stamp(self) -> float:
        """Return the simulation time of the latest observation."""
        stamp = self.session.get_observations().observation.stamp
        assert stamp is not None
        return stamp

    def _spread(self, duration: float) -> float:
        """Return how much the aperture changed over ``duration`` s."""
        values, end = [self._aperture()], time.monotonic() + duration
        while time.monotonic() < end:
            time.sleep(0.05)
            values.append(self._aperture())
        return max(values) - min(values)

    def _publish_blind(self, age: float) -> None:
        """Publish a joint state ``age`` s old on the blind session's topic."""
        message = JointState()
        stamp = self.application.get_clock().now().nanoseconds * 1e-9 - age
        message.header.stamp.sec = int(stamp)
        message.header.stamp.nanosec = int((stamp % 1.0) * 1e9)
        message.name = list(JOINTS[self.gripper])
        message.position = [0.0] * len(message.name)
        self.blind_publisher.publish(message)

    def _rest(self) -> None:
        """Wait until the fingers are still (a goal succeeds within its tolerance)."""
        self._wait_for(lambda: self._spread(0.3) < STILL, 5.0, 'the fingers to come to rest')

    def _open(self) -> None:
        result = self._result(self.session.open())
        self.assertIs(result.status, ExecutionStatus.SUCCEEDED, result.reason)
        self._rest()

    def _slow_move(
        self, session: GripperSession, timeout_s: float | None = None, slowest: bool = False
    ) -> CommandHandle:
        speed = (SLOWEST if slowest else SLOW)[self.gripper]
        return session.move(FREE, speed=speed, timeout_s=timeout_s)

    def _switch(self, activate: list[str], deactivate: list[str]) -> None:
        request = SwitchController.Request(
            activate_controllers=activate,
            deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT,
        )
        response = call_service(self.operator, self.switch, request, 10.0)
        assert isinstance(response, SwitchController.Response)
        self.assertTrue(response.ok)

    def setUp(self) -> None:
        # A failed test must not fail the next ones: recover (verified) first.
        if self.session.state.state is SessionState.RECOVERY_REQUIRED:

            def recovered() -> bool:
                try:
                    self.session.recover('reset between tests')
                except NotReadyError:
                    return False
                return True

            self._wait_for(recovered, 15.0, 'recovery between tests')
        self._wait_for(lambda: self.session.active is None, 15.0, 'the previous command')
        if self.session.engaged:
            self.assertIs(self._result(self.session.release()).status, ExecutionStatus.SUCCEEDED)

    # Tests ---------------------------------------------------------------

    def test_a_refused_commands_cause_no_motion(self) -> None:
        self._open()
        before = self._aperture()
        with self.assertRaises(UnsupportedOperationError):
            self.session.hold(1.0)
        with self.assertRaises(UnsupportedOperationError):
            self.session.stop()
        with self.assertRaises(InvalidCommandError):
            self.session.move(0.5)
        wrong = (
            NativeParameter(0.2, 'rad/s', 'driver_reference_speed')
            if self.gripper == 'franka_hand'
            else NativeParameter(0.01, 'm/s', 'finger_reference_speed')
        )
        with self.assertRaises(OperationRefusedError):
            self.session.move(FREE, speed=wrong)
        self.assertLess(self._spread(0.5), STILL)
        self.assertAlmostEqual(self._aperture(), before, delta=STILL)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_b_one_command_at_a_time(self) -> None:
        self._open()
        handle = self._slow_move(self.session)
        with self.assertRaises(BusyError):
            self.session.open()
        result = self._result(handle)
        self.assertIs(result.status, ExecutionStatus.SUCCEEDED, result.reason)
        self.assertEqual(result.gateway_outcome, 'succeeded')  # not preempted
        self.assertAlmostEqual(self._aperture(), FREE, delta=0.004)
        again = self._result(self.session.move(FREE))  # a repeated command
        self.assertIs(again.status, ExecutionStatus.SUCCEEDED, again.reason)
        handle.cancel()  # already finished: nothing happens
        self.assertFalse(result.cancel_requested)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_c_the_execution_deadline_cancels_and_verifies(self) -> None:
        self._open()
        start = self._aperture()
        begun = self._stamp()
        result = self._result(self._slow_move(self.session, timeout_s=0.4))
        self.assertIs(result.status, ExecutionStatus.TIMEOUT, result.reason)
        self.assertTrue(result.late and result.cancel_requested)
        self.assertIs(result.cancel_acknowledged, True)
        self.assertIs(result.motion, MotionDisposition.STATIONARY)
        stopped = self._aperture()
        # The deadline is wall-clock time; the motion needs simulation time.
        # Say how much simulation time passed, so that a host stall (the
        # simulation not advancing within the deadline) is told apart from
        # a goal that did not move.
        simulated = self._stamp() - begun
        self.assertLess(  # it moved, and stopped short
            stopped,
            start - 0.002,
            f'moved {start - stopped:.4f} m in {simulated:.3f} s of simulation time',
        )
        self.assertGreater(stopped, FREE + 0.002)
        self.assertLess(self._spread(0.5), STILL)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_d_cancel_during_motion(self) -> None:
        self._open()
        handle = self._slow_move(self.session)
        time.sleep(0.4)
        handle.cancel()
        result = self._result(handle)
        self.assertIs(result.status, ExecutionStatus.CANCELED, result.reason)
        self.assertIs(result.cancel_acknowledged, True)
        self.assertIs(result.motion, MotionDisposition.STATIONARY)
        self.assertGreater(self._aperture(), FREE + 0.002)
        self.assertLess(self._spread(0.5), STILL)
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_e_a_late_acceptance_is_never_on_time(self) -> None:
        self._open()
        result = self._result(self._slow_move(self.late))
        self.assertIs(result.status, ExecutionStatus.TIMEOUT, result.reason)
        self.assertTrue(result.late and result.cancel_requested)
        self.assertTrue(any(e.startswith('accepted late') for e in result.errors))
        self.assertIs(self.late.state.state, SessionState.IDLE)

    def test_f_cancel_during_a_loaded_grasp_keeps_the_grip(self) -> None:
        self._open()
        handle = self.session.grasp(0.0, speed=SLOW[self.gripper])
        # Contact: the fingers stop on the cylinder while the goal is still active.
        self._wait_for(lambda: self._aperture() < 0.06, 15.0, 'the approach')
        self._wait_for(lambda: self._spread(0.3) < STILL, 10.0, 'contact')
        self.assertFalse(handle.done(), 'the goal ended before it could be cancelled loaded')
        contact = self._aperture()
        self.assertLess(contact, 0.052)
        handle.cancel()
        result = self._result(handle)
        self.assertIs(result.status, ExecutionStatus.CANCELED, result.reason)
        self.assertIs(result.motion, MotionDisposition.STATIONARY)
        self.assertLess(self._aperture(), contact + 0.002)  # held, not opened
        self.assertTrue(self.session.engaged)
        with self.assertRaises(GripEngagedError):
            self.session.open()
        self.assertLess(self._aperture(), contact + 0.002)
        released = self._result(self.session.release())
        self.assertIs(released.status, ExecutionStatus.SUCCEEDED, released.reason)
        self.assertGreater(self._aperture(), contact + 0.01)
        self.assertFalse(self.session.engaged)

    def test_g_an_inactive_controller_refuses_commands(self) -> None:
        self._open()
        before = self._aperture()
        self._switch([], ['gripper_controller'])
        try:
            self._wait_for(lambda: bool(self.transport.readiness()), 10.0, 'not ready')
            with self.assertRaises(NotReadyError):
                self.session.move(FREE)
            self.assertLess(self._spread(0.5), STILL)
            self.assertAlmostEqual(self._aperture(), before, delta=STILL)
        finally:
            self._switch(['gripper_controller'], [])
        self._wait_for(lambda: not self.transport.readiness(), 10.0, 'ready again')
        self.assertIs(self.session.state.state, SessionState.IDLE)

    def test_h_an_unresolved_command_requires_recovery(self) -> None:
        self._open()
        # The slowest motion, so the fingers still move when recovery is first tried.
        result = self._result(self._slow_move(self.hasty, slowest=True))
        self.assertIs(result.status, ExecutionStatus.UNKNOWN, result.reason)
        self.assertIn('no terminal response', result.reason)
        self.assertIs(self.hasty.state.state, SessionState.RECOVERY_REQUIRED)
        with self.assertRaises(RecoveryRequiredError):
            self.hasty.open()
        with self.assertRaisesRegex(NotReadyError, 'moving'):
            self.hasty.recover('the goal is still running')  # the fingers are moving

        def recovered() -> bool:
            try:
                self.hasty.recover('fingers verified stationary')
            except NotReadyError:
                return False
            return True

        self._wait_for(recovered, 20.0, 'recovery')
        self.assertIs(self.hasty.state.state, SessionState.IDLE)
        self.assertAlmostEqual(self._aperture(), FREE, delta=0.004)  # the goal completed

    def test_i_stale_or_missing_feedback_refuses_commands(self) -> None:
        self._open()
        before = self._aperture()
        with self.assertRaisesRegex(NotReadyError, r'no current aperture observation \(missing'):
            self.blind.move(FREE)
        self._publish_blind(2.0)  # a joint state 2 s old
        self._wait_for(lambda: self.blind.observation_source.latest() is not None, 5.0, 'stale')
        with self.assertRaisesRegex(NotReadyError, r'no current aperture observation \(stale'):
            self.blind.move(FREE)
        self.assertLess(self._spread(0.5), STILL)
        self.assertAlmostEqual(self._aperture(), before, delta=STILL)

    def test_j_the_gateway_ends_a_goal_whose_application_vanished(self) -> None:
        self._open()
        node = rclpy.create_node('vanishing_application', parameter_overrides=[SIM_TIME])
        transport, source = GatewayTransport(node), JointStateSource(node)
        session = create_session(
            load_capabilities(), self.gripper, 'trajectory', transport, source
        )
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        self._wait_for(lambda: not transport.readiness(), 10.0, 'the vanishing application')
        self._wait_for(lambda: source.latest() is not None, 10.0, 'its joint states')
        spin_until(self.operator, lambda: False, 0.5)  # take in earlier outcomes
        self.outcomes.clear()
        session.move(FREE, speed=SLOW[self.gripper])
        time.sleep(0.3)
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()  # type: ignore[no-untyped-call]
        # The gateway runs the goal to its end (here: completion) on its own.
        spin_until(self.operator, lambda: bool(self.outcomes), 15.0)
        self.assertEqual(len(self.outcomes), 1, self.outcomes)
        self.assertIn(self.outcomes[0]['outcome'], ('succeeded', 'timeout'))
        self.assertGreater(float(str(self.outcomes[0]['duration'])), 0.8)  # the slow motion ran
        self._rest()
        self._open()

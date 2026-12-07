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
Integration test: simulation lifecycle through ROS 2.

Covers startup, pausing, explicit stepping, reset, deterministic replay
after reset, rejection of invalid lifecycle requests and clean shutdown,
using the single-joint backend fixture.
"""

from collections.abc import Iterator
import contextlib
from functools import partial
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from grasping_simulation.ros_testing import (
    call_service,
    JointStateMonitor,
    spin_until,
    wait_for_active_controllers,
)
import launch
import launch.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import mujoco
from mujoco_ros2_control_msgs.srv import ResetWorld, SetPause, StepSimulation
import pytest
import rclpy
from rclpy.client import Client
from rclpy.node import Node
from rclpy.publisher import Publisher
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PACKAGE_SHARE = Path(get_package_share_directory('grasping_simulation'))
SIM_NODE = '/mujoco_ros2_control_node'
TIMESTEP = 0.002  # mjcf/world.xml
REPLAY_TARGET = 0.04  # servo target of the 'replay' keyframe
SERVICE_TIMEOUT = 30.0


@pytest.mark.launch_test
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description() -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(PACKAGE_SHARE / 'launch' / 'simulation.launch.py'),
                launch_arguments={'system': 'slider_fixture'}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestSimulationLifecycle(unittest.TestCase):
    """Pause, step, reset and determinism of the running simulation."""

    node: Node
    clock: list[float]
    joints: JointStateMonitor
    command: Publisher
    pause_client: Client
    step_client: Client
    reset_client: Client

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_simulation_lifecycle')
        wait_for_active_controllers(
            cls.node, {'joint_state_broadcaster', 'position_controller'}, timeout=60.0
        )
        cls.clock = []
        cls.node.create_subscription(Clock, '/clock', cls._on_clock, 50)
        cls.joints = JointStateMonitor(cls.node)
        cls.command = cls.node.create_publisher(
            Float64MultiArray, '/position_controller/commands', 10
        )
        cls.pause_client = cls.node.create_client(SetPause, f'{SIM_NODE}/set_pause')
        cls.step_client = cls.node.create_client(StepSimulation, f'{SIM_NODE}/step_simulation')
        cls.reset_client = cls.node.create_client(ResetWorld, f'{SIM_NODE}/reset_world')

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def test_0_controller_spawner_finished(
        self, proc_info: launch_testing.ActiveProcInfoHandler
    ) -> None:
        # The spawner exits after activating the controllers; wait for it so
        # that the launch is not shut down while it is still exiting.
        proc_info.assertWaitForShutdown(process='spawner', timeout=60)

    @classmethod
    def _on_clock(cls, message: Clock) -> None:
        cls.clock.append(message.clock.sec + message.clock.nanosec * 1e-9)

    def _pause(self, paused: bool) -> None:
        response = call_service(
            self.node, self.pause_client, SetPause.Request(paused=paused), SERVICE_TIMEOUT
        )
        assert isinstance(response, SetPause.Response)
        self.assertTrue(response.success, response.message)

    def _step(self, steps: int) -> StepSimulation.Response:
        response = call_service(
            self.node, self.step_client, StepSimulation.Request(steps=steps), SERVICE_TIMEOUT
        )
        assert isinstance(response, StepSimulation.Response)
        return response

    def _reset(self, keyframe: str = '') -> ResetWorld.Response:
        response = call_service(
            self.node, self.reset_client, ResetWorld.Request(keyframe=keyframe), SERVICE_TIMEOUT
        )
        assert isinstance(response, ResetWorld.Response)
        return response

    def _latest_clock(self) -> float:
        start = len(self.clock)
        spin_until(self.node, lambda: len(self.clock) > start, timeout=5.0)
        return self.clock[-1]

    def _settle_messages(self, wall_seconds: float = 0.3) -> None:
        deadline = time.monotonic() + wall_seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_1_runs_after_startup(self) -> None:
        first = self._latest_clock()
        self._settle_messages(0.5)
        self.assertGreater(self._latest_clock(), first)

    def _clock_count_exceeds(self, count: int) -> bool:
        return len(self.clock) > count

    def _clock_by_stepping(self) -> tuple[float, int]:
        """
        Read the simulation time while paused; return (time, steps taken).

        While paused, /clock is published only when a step runs, and the
        publisher drops a message if the previous one is still in flight.
        Single steps are taken until one published value is received; that
        value is the exact time after those steps.
        """
        for steps in range(1, 51):
            received = len(self.clock)
            self.assertTrue(self._step(1).success)
            if spin_until(self.node, partial(self._clock_count_exceeds, received), timeout=1.0):
                self._settle_messages(0.1)
                return self.clock[-1], steps
        self.fail('no /clock message received after 50 single steps')

    def test_2_pause_and_step(self) -> None:
        self._pause(True)
        try:
            before, _ = self._clock_by_stepping()
            # Paused: no time passes and no clock is published.
            received = len(self.clock)
            self._settle_messages(0.5)
            self.assertEqual(len(self.clock), received, 'clock published while paused')

            response = self._step(50)
            self.assertTrue(response.success, response.message)
            # Let /clock messages from the 50 steps arrive first: a late one
            # would otherwise be taken for the value after the next step.
            self._settle_messages(0.5)
            after, extra_steps = self._clock_by_stepping()
            self.assertAlmostEqual(after - before, (50 + extra_steps) * TIMESTEP, places=9)
        finally:
            self._pause(False)

    def test_3_invalid_requests_are_rejected(self) -> None:
        # Stepping requires a paused simulation.
        response = self._step(10)
        self.assertFalse(response.success)
        self._pause(True)
        try:
            self.assertFalse(self._step(0).success)
            reset = self._reset(keyframe='no_such_keyframe')
            self.assertFalse(reset.success)
        finally:
            self._pause(False)

    def test_4_reset_restores_initial_state(self) -> None:
        target = 0.05

        def at_target() -> bool:
            self.command.publish(Float64MultiArray(data=[target]))
            position = self.joints.position('slider_joint')
            return position is not None and abs(position - target) < 1e-3

        self.assertTrue(spin_until(self.node, at_target, timeout=15.0))
        self._pause(True)
        try:
            before, _ = self._clock_by_stepping()
            with self._recorded_positions() as positions:
                self.assertTrue(self._reset().success)
                self.assertTrue(self._step(50).success)
                self._settle_messages()
            # The reset puts the joint back at its initial position (0 m). The
            # position controller still holds 0.05 m and drives it back, so
            # the reset is visible as the minimum of the samples after it.
            self.assertTrue(positions, 'no joint states after reset')
            self.assertLess(min(positions), 2e-3)
            # Simulation time is preserved by the reset (ROS clock continuity).
            after, _ = self._clock_by_stepping()
            self.assertGreater(after, before)
        finally:
            self._pause(False)

    @contextlib.contextmanager
    def _recorded_positions(self) -> Iterator[list[float]]:
        """Collect slider positions published on /joint_states meanwhile."""
        positions: list[float] = []

        def record(message: JointState) -> None:
            positions.append(float(message.position[0]))

        subscription = self.node.create_subscription(JointState, '/joint_states', record, 500)
        self._settle_messages()  # drain messages queued before recording
        positions.clear()
        try:
            yield positions
        finally:
            self.node.destroy_subscription(subscription)

    def test_5_replay_matches_reference_physics(self) -> None:
        """
        A replay through ROS reproduces the reference trajectory exactly.

        mujoco_ros2_control steps physics in its own thread; the controller
        manager samples state and stages commands asynchronously, so neither
        the instants sampled on /joint_states nor their header stamps are
        aligned with physics steps. Determinism is therefore checked on the
        values: every position published after a reset must be bit-identical
        to a state of the reference trajectory computed with the MuJoCo Python
        bindings (same MuJoCo version) from the same keyframe, in order, in
        two consecutive replays. The command is held constant at the
        keyframe's servo target so the replay does not depend on when the
        controller first writes after the reset.
        """
        reference = _reference_trajectory(steps=100)

        def holding_command() -> bool:
            self.command.publish(Float64MultiArray(data=[REPLAY_TARGET]))
            position = self.joints.position('slider_joint')
            return position is not None and abs(position - REPLAY_TARGET) < 1e-3

        self.assertTrue(spin_until(self.node, holding_command, timeout=15.0))

        self._pause(True)
        try:
            for replay in range(2):
                with self._recorded_positions() as positions:
                    reset = self._reset(keyframe='replay')
                    self.assertTrue(reset.success, reset.message)
                    self.assertTrue(self._step(len(reference)).success)
                    self._settle_messages()
                self.assertGreaterEqual(len(positions), 10, f'replay {replay}: too few samples')
                indices = []
                for position in positions:
                    self.assertIn(position, reference, f'replay {replay}: {position!r}')
                    indices.append(reference.index(position))
                self.assertEqual(indices, sorted(indices), f'replay {replay}: out of order')
        finally:
            self._pause(False)


def _reference_trajectory(steps: int) -> list[float]:
    """Slider positions after each step from the 'replay' keyframe, in Python."""
    model = mujoco.MjModel.from_xml_path(str(PACKAGE_SHARE / 'mjcf' / 'fixtures' / 'slider.xml'))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('replay').id)
    trajectory = []
    for _ in range(steps):
        mujoco.mj_step(model, data)
        trajectory.append(float(data.qpos[0]))
    return trajectory


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """All processes exit cleanly when the launch is shut down."""

    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

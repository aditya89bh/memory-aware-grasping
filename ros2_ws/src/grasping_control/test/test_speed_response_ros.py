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
Speed response through the gripper command gateway, on both grippers.

Each gripper runs with its default actuation (force_pid), once without an
object and once with ``cylinder_d50`` (launch parametrised by ``system`` and
``object_name``). Every goal goes through ``/gripper/command`` with a speed
limit; the response is measured from ``/joint_states`` (simulation-time
stamps), as a client would see it:

- without an object, closing and opening at three speeds: motion onset to
  90 % of the stroke takes about 0.9 x stroke / speed, and the mean speed
  between 10 % and 90 % of the stroke matches the commanded speed;
- with the object, closing at three speeds: the fingers stop at the same
  position (the object), later at lower speeds, after about the travel to
  the object divided by the speed.

No simulator ground truth is used; first-contact times from ground truth are
validated headless (grasping_simulation/test/test_speed_response.py).
"""

from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from grasping_control.limits import load_limits
from grasping_control.ros_testing import send_command, wait_for_gateway_ready
from grasping_simulation.ros_testing import spin_until
import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from rclpy.action.client import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

LAUNCH = Path(get_package_share_directory('grasping_control')) / 'launch'
GOAL_TIMEOUT = 30.0
# (open, closed) commanded in joint units; the Robotiq pads meet at about
# 0.78 rad.
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.75)}
# Three speeds within each gripper's configured range (config/grippers.yaml).
SPEEDS = {'franka_hand': (0.02, 0.05, 0.1), 'robotiq_2f85': (0.2, 0.8, 1.5)}
OBJECT = 'cylinder_d50'

Sample = tuple[float, float]  # (simulation time, position)


@pytest.mark.launch_test
@launch_testing.parametrize(  # type: ignore[untyped-decorator]
    'system, object_name',
    [('franka_hand', ''), ('franka_hand', OBJECT), ('robotiq_2f85', ''), ('robotiq_2f85', OBJECT)],
)
@launch_testing.markers.keep_alive  # type: ignore[untyped-decorator]
def generate_test_description(system: str, object_name: str) -> launch.LaunchDescription:
    return launch.LaunchDescription(
        [
            launch.actions.IncludeLaunchDescription(
                str(LAUNCH / 'gripper_control.launch.py'),
                launch_arguments={'system': system, 'object': object_name}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def time_to(samples: list[Sample], start: float, target: float, fraction: float) -> float:
    """Return the first sample time at ``fraction`` of the way to ``target``."""
    level = start + fraction * (target - start)
    direction = 1.0 if target > start else -1.0
    return next(t for t, position in samples if (position - level) * direction >= 0)


class TestSpeedResponse(unittest.TestCase):
    """Measured stroke durations and stopping times at different speeds."""

    node: Node
    gateway: ActionClient
    joint: str
    samples: list[Sample]

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('test_speed_response')
        cls.gateway = ActionClient(  # type: ignore[no-untyped-call]
            cls.node, ParallelGripperCommand, '/gripper/command'
        )
        cls.samples = []
        cls.joint = ''
        cls.node.create_subscription(
            JointState, '/joint_states', cls._on_joint_states, qos_profile_sensor_data
        )
        wait_for_gateway_ready(cls.node, timeout=60.0)

    @classmethod
    def _on_joint_states(cls, message: JointState) -> None:
        if cls.joint in message.name:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            cls.samples.append((stamp, message.position[message.name.index(cls.joint)]))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()  # type: ignore[no-untyped-call]
        rclpy.shutdown()

    def _move(self, system: str, target: float, speed: float) -> list[Sample]:
        """Command ``target`` at ``speed``; return the joint samples meanwhile."""
        type(self).joint = load_limits()[system].joint
        spin_until(self.node, lambda: False, 0.3)  # at rest before the goal
        first = len(self.samples)
        result = send_command(self.node, self.gateway, target, GOAL_TIMEOUT, velocity=speed)
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED, (target, speed))
        begin = max(first - 1, 0)  # include the last sample before the goal
        return self.samples[begin:]

    def _open(self, system: str) -> None:
        opened, _ = STROKE[system]
        self._move(system, opened, max(SPEEDS[system]))

    def test_stroke_duration_follows_the_speed(self, system: str, object_name: str) -> None:
        if object_name:
            self.skipTest('free motion only')
        opened, closed = STROKE[system]
        full = abs(closed - opened)
        for start, target in ((opened, closed), (closed, opened)):
            durations = []
            for speed in SPEEDS[system]:
                self._move(system, start, max(SPEEDS[system]))
                samples = self._move(system, target, speed)
                onset = time_to(samples, start, target, 0.01)
                duration = time_to(samples, start, target, 0.9) - onset
                ideal = 0.9 * full / speed
                print(
                    f'{system} {start}->{target} at {speed}: '
                    f'onset to 90 % {duration:.3f} s (ideal {ideal:.3f} s)'
                )
                # Within 0.1 s (sampling, controller rate) plus 10 %.
                self.assertAlmostEqual(duration, ideal, delta=0.1 + 0.1 * ideal)
                ten, ninety = (time_to(samples, start, target, f) for f in (0.1, 0.9))
                mean_speed = 0.8 * full / (ninety - ten)
                # The speed limit is the reference's ramp rate. The finger
                # lags the reference at first and catches up later, so between
                # 10 % and 90 % it can move faster than the ramp: the Franka
                # opening at 0.1 m/s averages +14 % in the deterministic
                # headless replica and +16 % was measured in CI
                # (speed-control-design.md, Limitations). Hence -15 % / +25 %.
                self.assertGreater(mean_speed, 0.85 * speed)
                self.assertLess(mean_speed, 1.25 * speed)
                durations.append(duration)
            self.assertGreater(durations[0], durations[1])
            self.assertGreater(durations[1], durations[2])

    def test_fingers_stop_at_the_object(self, system: str, object_name: str) -> None:
        if not object_name:
            self.skipTest('needs the grasp object')
        opened, closed = STROKE[system]
        full = abs(closed - opened)
        stops = []
        for speed in SPEEDS[system]:
            self._open(system)
            samples = self._move(system, closed, speed)
            rest = samples[-1][1]
            onset = time_to(samples, opened, closed, 0.01)
            # Stopped: the first sample within 2 % of the stroke of the final
            # position (the object holds the fingers short of the target).
            stopped = next(t for t, position in samples if abs(position - rest) < 0.02 * full)
            travel = abs(rest - opened)
            print(
                f'{system} close on {object_name} at {speed}: stopped at {rest:.4f} '
                f'after {stopped - onset:.3f} s (travel / speed {travel / speed:.3f} s)'
            )
            self.assertGreater(abs(rest - closed), 0.1 * full, 'did not stop at the object')
            self.assertAlmostEqual(
                stopped - onset, travel / speed, delta=0.15 + 0.15 * travel / speed
            )
            stops.append((stopped - onset, rest))
        times = [t for t, _ in stops]
        self.assertGreater(times[0], times[1])
        self.assertGreater(times[1], times[2])
        positions = [rest for _, rest in stops]
        self.assertLess(max(positions) - min(positions), 0.03 * full)

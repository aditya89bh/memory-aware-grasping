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
The experimental bench laser sensor model as a ROS 2 node (05B C06).

Started by simulation.launch.py only with ``experimental_sensing:=true``.
For each bench laser of the gripper (``retention_sensors.BEAMS``) it
reads the ideal ray distance that mujoco_ros2_control's
``RangefinderLidarPlugin`` publishes on
``observations.SENSOR_MODEL_NAMESPACE/raw/<beam>`` (a single-beam
``sensor_msgs/LaserScan``; a negative range is no hit), applies the
declared sensor model (``retention_sensors.LaserModel``) and publishes
the result as ``grasping_interfaces/msg/SensorObservation`` on
``observations.EXPERIMENTAL_SENSING_NAMESPACE/<beam>``, ``latency_s``
after the measurement (simulation time). The raw ray never leaves this
node; only the modelled observation is published.

Parameters: ``gripper`` (required), ``seed`` (the noise generator's seed,
recorded by the caller; default 0).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence
import math
import random

from grasping_interfaces.msg import SensorObservation
from grasping_simulation import observations, retention_sensors
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import LaserScan

NODE = 'bench_laser_sensor_model'
# How often pending observations are checked for publication (simulation time).
PUBLISH_PERIOD_S = 0.001
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]


def raw_topic(beam: str) -> str:
    """Return the sensor-model-internal topic of a beam's ideal ray."""
    return f'{observations.SENSOR_MODEL_NAMESPACE}/raw/{beam}'


def observation_topic(beam: str) -> str:
    """Return the topic of a beam's modelled observations."""
    return f'{observations.EXPERIMENTAL_SENSING_NAMESPACE}/{beam}'


class _Sensor:
    def __init__(self, node: BenchLaserNode, gripper: str, beam: str, seed: int) -> None:
        self.node = node
        self.gripper = gripper
        self.beam = beam
        self.rng: random.Random = retention_sensors.seeded(seed, gripper, beam)
        self.sequence = 0
        self.pending: deque[tuple[float, SensorObservation]] = deque()
        self.publisher = node.create_publisher(SensorObservation, observation_topic(beam), 50)
        node.create_subscription(LaserScan, raw_topic(beam), self.on_ray, qos_profile_sensor_data)

    def on_ray(self, scan: LaserScan) -> None:
        ray = float(scan.ranges[0]) if scan.ranges else math.nan
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        measurement = self.node.model.measure(ray, self.rng)
        message = SensorObservation()
        message.stamp = scan.header.stamp
        message.sensor_id = retention_sensors.sensor_id(self.gripper, self.beam)
        message.sequence = self.sequence
        message.quantity = 'distance'
        message.unit = 'm'
        message.value = measurement.value
        message.uncertainty = measurement.uncertainty
        message.validity = measurement.validity
        message.calibration_version = retention_sensors.CALIBRATION_VERSION
        message.provenance = f'simulated:{self.node.model.version}'
        self.sequence += 1
        self.pending.append((stamp + self.node.model.latency_s, message))

    def publish_due(self, now: float) -> None:
        while self.pending and self.pending[0][0] <= now:
            self.publisher.publish(self.pending.popleft()[1])


class BenchLaserNode(Node):
    """Publishes the modelled observations of one gripper's bench lasers."""

    def __init__(self) -> None:
        """Read the parameters and connect every beam of the gripper."""
        super().__init__(NODE, parameter_overrides=[SIM_TIME])
        gripper = str(self.declare_parameter('gripper', '').value)
        seed = int(self.declare_parameter('seed', 0).value)
        if gripper not in retention_sensors.BEAMS:
            raise ValueError(f'no bench sensors for gripper {gripper!r}')
        self.model = retention_sensors.LaserModel()
        self.sensors = [
            _Sensor(self, gripper, beam.name, seed) for beam in retention_sensors.BEAMS[gripper]
        ]
        self.create_timer(PUBLISH_PERIOD_S, self._publish)
        self.get_logger().info(  # type: ignore[no-untyped-call]
            f'EXPERIMENTAL bench lasers for {gripper} (seed {seed}): {self.model.to_record()}'
        )

    def _publish(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        for sensor in self.sensors:
            sensor.publish_due(now)


def main(argv: Sequence[str] | None = None) -> None:
    """Run the node until shutdown."""
    rclpy.init(args=list(argv) if argv is not None else None)
    node = BenchLaserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()  # type: ignore[no-untyped-call]
        try_shutdown()

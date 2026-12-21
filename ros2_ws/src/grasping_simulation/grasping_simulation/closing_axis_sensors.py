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
Experimental closing-axis bench lasers and their headless bench (05D C06).

**Experimental, disabled by default, not authorised.** The candidate of
docs/architecture/closing-axis-observability-investigation.md, section
5.6, added to the 05B bench (``retention_sensors``, which is unchanged):

- ``closing_low_pos`` / ``closing_low_neg`` (**Franka only**): a laser
  pair on one line along the closing axis (y), on a fixed plane
  ``PLANE_CLEARANCE_M`` below the lowest point the Franka fingers ever
  reach (they slide horizontally; ``FRANKA_FINGER_LOW_M``), each
  ``CLOSING_STANDOFF_M`` from the grasp axis and pointing at it. They read
  the gripped faces where they extend below the fingertips. The Robotiq
  pads swing below the objects, so it has no such plane (investigation,
  section 5.3) and no pair.
- ``laser_bottom_mirror`` (**both grippers**): the 05B bottom beam
  mirrored across the closing plane (10 mm the other side along the free
  axis), upward. With the bottom beam it reads two points of the bottom
  face; their difference is a tilt about the closing axis.

Every beam is a MuJoCo ``rangefinder`` on a world-fixed site (the ray to
the nearest surface of another body), turned into a measurement by the
**same** sensor model as 05B (``retention_sensors.LaserModel``,
``laser-displacement-model/1``: 50 to 150 mm, 0.05 mm noise, 0.01 mm
resolution, +/-0.1 mm linearity, 0.5 % dropouts, 100 Hz, 5 ms latency,
0.076 mm one-sigma). Every number is an assumption for this sensor class,
not a datasheet. Calibration ``closing-axis-bench-calibration/1``: the
poses below (pair collinearity from a gauge bar, plane height from a gauge
block against the fingertips, mirror offset from a gauge) and the model's
range calibration.

Where it is available:

- scenes: ``scenes.write_scene(..., bench_sensors=True,
  closing_sensors=True)`` adds the sites and sensors; nothing else in the
  scene changes, and no other scene has them;
- observations: ``HeadlessBench`` samples every bench beam (05B and these)
  of a headless simulation at ``RATE_HZ`` and returns
  ``independent-sensor-observation/1`` records, the schema of the 05B/05C
  recordings. It reads only the rangefinders: never the object's pose;
- **not in ROS 2**: mujoco_ros2_control's lidar plugin and the bench node
  are not configured for these beams. They are used only by the 05D
  development feasibility checks (benchmarks/closing_axis).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
from typing import Any

from grasping_simulation import retention_sensors
from grasping_simulation.retention_sensors import Beam, LaserModel
import mujoco

SENSOR_SET_VERSION = 'closing-axis-bench/0.1'
CALIBRATION_VERSION = 'closing-axis-bench-calibration/1'
SCHEMA = 'independent-sensor-observation/1'
RATE_HZ = retention_sensors.RATE_HZ
# Lowest point of the Franka finger bodies at every aperture (m): the
# fingers slide horizontally, so it is one height (feasibility check,
# investigation section 5.3).
FRANKA_FINGER_LOW_M = 0.1368
PLANE_CLEARANCE_M = 0.003
CLOSING_PLANE_M = FRANKA_FINGER_LOW_M - PLANE_CLEARANCE_M
CLOSING_STANDOFF_M = 0.120
MIRROR_OFFSET_M = 0.010

_TO_PLUS_Y = (math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0)
_TO_MINUS_Y = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)
_UP = (1.0, 0.0, 0.0, 0.0)

# The candidate beams per gripper (world frame; the gripper is fixed).
BEAMS: dict[str, tuple[Beam, ...]] = {
    'franka_hand': (
        Beam('closing_low_pos', (0.0, CLOSING_STANDOFF_M, CLOSING_PLANE_M), _TO_MINUS_Y),
        Beam('closing_low_neg', (0.0, -CLOSING_STANDOFF_M, CLOSING_PLANE_M), _TO_PLUS_Y),
        Beam('laser_bottom_mirror', (-MIRROR_OFFSET_M, 0.0, 0.020), _UP),
    ),
    'robotiq_2f85': (Beam('laser_bottom_mirror', (0.0, -MIRROR_OFFSET_M, 0.020), _UP),),
}
# The closing-axis pair: (beam looking towards -closing, beam looking towards +closing).
PAIRS: dict[str, tuple[str, str]] = {'franka_hand': ('closing_low_pos', 'closing_low_neg')}
# The bottom pair: (05B bottom beam, mirror) and their free-axis offsets (m).
BOTTOM_PAIRS: dict[str, tuple[str, str, float, float]] = {
    'franka_hand': ('laser_bottom', 'laser_bottom_mirror', 0.010, -MIRROR_OFFSET_M),
    'robotiq_2f85': ('laser_bottom', 'laser_bottom_mirror', 0.010, -MIRROR_OFFSET_M),
}


def beam_direction(beam: Beam) -> tuple[float, float, float]:
    """Return the beam's unit direction (the site's z axis) in the world frame."""
    w, x, y, z = beam.quat
    return (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))


def sensor_id(gripper: str, beam: str) -> str:
    """Return the observation's sensor id (the 05B naming)."""
    return retention_sensors.sensor_id(gripper, beam)


def mjcf_elements(gripper: str) -> tuple[str, str]:
    """Return the MJCF sites (worldbody) and rangefinder sensors of the candidate beams."""
    if gripper not in BEAMS:
        raise ValueError(f'no closing-axis bench for {gripper!r}')
    sites = []
    sensors = []
    for beam in BEAMS[gripper]:
        position = ' '.join(f'{v:.6g}' for v in beam.position)
        quat = ' '.join(f'{v:.12g}' for v in beam.quat)
        sites.append(f'<site name="{beam.site()}" pos="{position}" quat="{quat}" size="0.002"/>')
        sensors.append(f'<rangefinder name="{beam.sensor()}" site="{beam.site()}" data="dist"/>')
    return '\n    '.join(sites), '\n    '.join(sensors)


def all_beams(gripper: str) -> tuple[Beam, ...]:
    """Return every bench beam of ``gripper``: the 05B pair, then the candidates."""
    return (*retention_sensors.BEAMS[gripper], *BEAMS[gripper])


def calibration_version(beam: str) -> str:
    """Return the calibration a beam's observations carry."""
    if beam in {b.name for b in retention_sensors.BEAMS['franka_hand']}:
        return retention_sensors.CALIBRATION_VERSION
    return CALIBRATION_VERSION


def seeded(seed: int, gripper: str, beam: str) -> random.Random:
    """Return the reproducible noise generator of one sensor in one run."""
    if beam in {b.name for b in retention_sensors.BEAMS[gripper]}:
        return retention_sensors.seeded(seed, gripper, beam)
    return random.Random(f'{seed}/{SENSOR_SET_VERSION}/{gripper}/{beam}')


@dataclass
class HeadlessBench:
    """
    Sample a headless simulation's bench beams into observation records.

    ``sample`` is called by the harness every simulation step; a beam is
    measured when its 100 Hz period has elapsed. Each record keeps its
    measurement time (``stamp``) and its publication time (``published``,
    ``stamp`` plus the model's latency). Only the rangefinder readings are
    used: the object's pose is never read.
    """

    model: mujoco.MjModel
    data: mujoco.MjData
    gripper: str
    trial_id: str
    seed: int
    laser: LaserModel = field(default_factory=LaserModel)

    def __post_init__(self) -> None:
        """Prepare one generator and sequence counter per beam."""
        self.beams = all_beams(self.gripper)
        self.generators = {b.name: seeded(self.seed, self.gripper, b.name) for b in self.beams}
        self.sequences = dict.fromkeys(self.generators, 0)
        self.next_due = 0.0
        self.records: list[dict[str, Any]] = []

    def sample(self) -> None:
        """Measure every beam if its sampling period has elapsed."""
        now = float(self.data.time)
        if now + 1e-9 < self.next_due:
            return
        self.next_due = now + 1.0 / self.laser.rate_hz
        for beam in self.beams:
            ray = float(self.data.sensor(beam.sensor()).data[0])
            measurement = self.laser.measure(ray, self.generators[beam.name])
            self.sequences[beam.name] += 1
            self.records.append(
                {
                    'trial_id': self.trial_id,
                    'schema': SCHEMA,
                    'stamp': round(now, 6),
                    'published': round(now + self.laser.latency_s, 6),
                    'sensor_id': sensor_id(self.gripper, beam.name),
                    'sequence': self.sequences[beam.name],
                    'quantity': 'distance',
                    'unit': 'm',
                    'value': measurement.value,
                    'uncertainty': measurement.uncertainty,
                    'validity': measurement.validity,
                    'calibration_version': calibration_version(beam.name),
                    'provenance': f'simulated:{self.laser.version}',
                }
            )

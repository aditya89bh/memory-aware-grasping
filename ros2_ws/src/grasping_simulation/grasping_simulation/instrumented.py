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
Instrumented-gripper configuration: fingertip touch sensors (experimental).

**Not a stock capability.** Neither the Franka hand nor the Robotiq 2F-85
has fingertip force or contact sensing; this models an *add-on* tactile pad
on each finger (docs/architecture/gripper-sensing-feasibility.md, proposal
6). Disabled by default: only ``scenes.headless_scene(..., instrumented=True)``
adds the sensors, the ROS 2 scenes never do, and mujoco_ros2_control 0.1.4
cannot publish MuJoCo ``touch`` sensors, so no application can read them.
Benchmarks read them offline.

Sensor model. One MuJoCo ``touch`` sensor per finger, on a box site that
encloses the finger's contact pads: the sum of the normal forces of the
contacts inside the site volume that involve the finger body (N). It
reports any contact there, with the object or the other finger. MuJoCo
contact forces depend on the soft-contact parameters (``solref``,
``solimp``) and the pad geometry; no tactile pad was calibrated, so the
reading is close to simulator ground truth. Noise, resolution and a
threshold are applied by the caller (``sensed``) with parameters that are
**assumptions** for sensitivity studies, not datasheet values.

Actuator effort. ``actuator_effort`` returns the simulated actuator output
(Franka: tendon force, N; Robotiq: driver torque, N*m). With force_pid it is
the position controller's clamped output. The Robotiq hardware reports a
motor current (``gCU``) that depends on this load plus friction and gear
losses; no current model exists, so the value is kept as a torque and never
converted. The Franka hand reports no force or current at all.
"""

from __future__ import annotations

from dataclasses import dataclass
import random

import mujoco

# Touch sites (gripper -> (finger body, site position, half sizes) per finger),
# in the finger body's frame, enclosing its collision pads with about 1 mm of
# margin (positions from the MJCF pad geoms).
TOUCH_SITES: dict[str, dict[str, tuple[tuple[float, ...], tuple[float, ...]]]] = {
    # Five pad boxes per finger: x within 8.5 mm, y 0 to 9.5 mm, z 36 to 53 mm.
    'franka_hand': {
        'left_finger': ((0.0, 0.005, 0.0445), (0.0095, 0.0065, 0.0095)),
        'right_finger': ((0.0, 0.005, 0.0445), (0.0095, 0.0065, 0.0095)),
    },
    # Two pad boxes per pad body: x 11 mm, y -6.6 to 1.4 mm, z 0 to 37.5 mm.
    'robotiq_2f85': {
        'left_pad': ((0.0, -0.0026, 0.01875), (0.012, 0.005, 0.0195)),
        'right_pad': ((0.0, -0.0026, 0.01875), (0.012, 0.005, 0.0195)),
    },
}


def sensor_name(body: str) -> str:
    """Return the touch sensor's (and its site's) name for a finger body."""
    return f'instrumented_touch_{body}'


def add_touch_sensors(spec: mujoco.MjSpec, gripper: str) -> list[str]:
    """Add one touch site and sensor per finger of ``gripper`` to ``spec``."""
    names = []
    for body, (position, half_sizes) in TOUCH_SITES[gripper].items():
        name = sensor_name(body)
        spec.body(body).add_site(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=list(half_sizes),
            pos=list(position),
            group=5,  # hidden in the default viewer groups
        )
        spec.add_sensor(
            name=name,
            type=mujoco.mjtSensor.mjSENS_TOUCH,
            objtype=mujoco.mjtObj.mjOBJ_SITE,
            objname=name,
        )
        names.append(name)
    return names


def touch(model: mujoco.MjModel, data: mujoco.MjData, gripper: str) -> dict[str, float]:
    """Return each finger's touch reading (N): exact, before any sensor model."""
    return {body: float(data.sensor(sensor_name(body)).data[0]) for body in TOUCH_SITES[gripper]}


def actuator_effort(data: mujoco.MjData, actuator: str) -> float:
    """Return the actuator's output in its own unit (Franka N, Robotiq N*m)."""
    return float(data.actuator(actuator).force[0])


@dataclass(frozen=True)
class TouchModel:
    """
    An assumed pad model: Gaussian noise, a resolution and a contact threshold.

    Every parameter is an assumption for sensitivity studies (no tactile pad
    was calibrated); the default is the exact simulator value.
    """

    noise_std_n: float = 0.0
    resolution_n: float = 0.0
    threshold_n: float = 0.0

    def sensed(self, value: float, rng: random.Random) -> float:
        """Return what the modelled pad reports for a true normal force ``value``."""
        reading = value + (rng.gauss(0.0, self.noise_std_n) if self.noise_std_n else 0.0)
        if self.resolution_n:
            reading = round(reading / self.resolution_n) * self.resolution_n
        return max(reading, 0.0)

    def in_contact(self, value: float, rng: random.Random) -> bool:
        """Return whether the modelled pad reports contact."""
        return self.sensed(value, rng) > self.threshold_n

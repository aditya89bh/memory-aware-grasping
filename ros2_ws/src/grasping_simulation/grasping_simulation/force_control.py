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
Headless replica of the force_pid position loop, for analysis without ROS.

In ROS 2 the loop is closed by mujoco_ros2_control with control_toolbox's PID
(config/<gripper>/pids.yaml) at the controller-manager rate, tracking the
joint_trajectory_controller reference. This module reproduces it in the
MuJoCo Python bindings so that the force-actuated models can be validated
and characterised deterministically: a discrete PI at 100 Hz, output clamped
to the effort limit, with conditional integration (the integral is frozen
while the output saturates), on the error of the actuated joint, following
a linear reference ramp. It approximates, and does not replace, the
control_toolbox implementation; ROS 2 tests measure the real loop.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
import math
from pathlib import Path

from grasping_simulation.headless import HeadlessSimulation
import yaml

CONTROL_PERIOD = 0.01  # s: controller-manager update rate 100 Hz

Sample = tuple[float, float, float]  # (simulation time, reference, position)


@dataclass(frozen=True)
class PidGains:
    """Position PID gains of one gripper (control_toolbox parameter names)."""

    p: float
    i: float
    d: float
    u_clamp_max: float  # the default effort limit
    u_clamp_min: float


def load_gains(pids_file: Path, joint: str) -> PidGains:
    """Read ``joint``'s position gains from a mujoco_ros2_control PID file."""
    with pids_file.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    gains = data['/**']['ros__parameters']['pid_gains']['position'][joint]
    return PidGains(
        p=float(gains['p']),
        i=float(gains['i']),
        d=float(gains['d']),
        u_clamp_max=float(gains['u_clamp_max']),
        u_clamp_min=float(gains['u_clamp_min']),
    )


class RampController:
    """Discrete PI with output clamp tracking a linear ramp of the reference."""

    def __init__(self, sim: HeadlessSimulation, actuator: str, gains: PidGains) -> None:
        """Control ``actuator`` (named after its joint) of ``sim`` with ``gains``."""
        self.sim = sim
        self.actuator = actuator
        self.gains = gains
        self.effort = gains.u_clamp_max
        self._integral = 0.0
        self._previous_error: float | None = None
        self._steps = max(1, round(CONTROL_PERIOD / sim.model.opt.timestep))
        self.reference = self.position()

    def position(self) -> float:
        """Return the measured position of the actuated joint."""
        return float(self.sim.data.joint(self.actuator).qpos[0])

    def update(self) -> float:
        """Compute and apply one control output; return it."""
        error = self.reference - self.position()
        derivative = 0.0
        if self._previous_error is not None:
            derivative = (error - self._previous_error) / CONTROL_PERIOD
        self._previous_error = error
        candidate = self._integral + self.gains.i * error * CONTROL_PERIOD
        unclamped = self.gains.p * error + candidate + self.gains.d * derivative
        if abs(unclamped) < self.effort:
            self._integral = candidate  # conditional integration
        output = self.gains.p * error + self._integral + self.gains.d * derivative
        output = max(-self.effort, min(self.effort, output))
        self.sim.data.actuator(self.actuator).ctrl[0] = output
        return output

    def ramp(self, target: float, speed: float, duration: float) -> Iterator[Sample]:
        """
        Ramp the reference to ``target`` at ``speed`` and run for ``duration`` s.

        Yield a (time, reference, position) sample after each control period,
        so that a caller can inspect the simulation (e.g. contacts) as it runs.
        """
        start = self.reference
        ramp = max(abs(target - start) / speed, CONTROL_PERIOD)
        elapsed = 0.0
        for _ in range(math.ceil(duration / CONTROL_PERIOD)):
            fraction = min(elapsed / ramp, 1.0)
            self.reference = start + (target - start) * fraction
            self.update()
            self.sim.step(self._steps)
            elapsed += CONTROL_PERIOD
            yield (self.sim.time, self.reference, self.position())

    def move(self, target: float, speed: float, duration: float) -> list[Sample]:
        """Run :meth:`ramp` to the end; return its samples."""
        return list(self.ramp(target, speed, duration))

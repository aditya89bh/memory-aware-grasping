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
Speed response of the force-actuated grippers (actuation force_pid), headless.

The position loop is the headless replica of the ROS 2 loop
(grasping_simulation.force_control); ROS 2 tests measure the real loop
(grasping_control/test/test_speed_response_ros.py). For both grippers, at
three speeds within the configured range:

- closing and opening durations (motion onset to 90 % of the stroke) match
  stroke / speed, and slower speeds take longer;
- displacement over time follows the reference ramp (tracking error);
- with a grasp object (cylinder_d50) the first contact comes later at lower
  speeds, at the same finger position, at the time the ramp predicts.

Contacts are simulator ground truth, read here only to evaluate the
response; the controller never sees them.
"""

from dataclasses import dataclass
from pathlib import Path

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.force_control import load_gains, RampController, Sample
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MJCF = PACKAGE_ROOT / 'mjcf'
CONFIG = PACKAGE_ROOT / 'config'
# (open, closed) in joint units; the Robotiq pads meet at about 0.78 rad.
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.75)}
# Three speeds within each gripper's configured range (config/grippers.yaml).
SPEEDS = {'franka_hand': (0.01, 0.05, 0.1), 'robotiq_2f85': (0.2, 1.0, 1.5)}
SETTLE = 1.0  # s run after the ramp
OBJECT = 'cylinder_d50'


@dataclass(frozen=True)
class Stroke:
    """One measured stroke."""

    samples: list[Sample]
    ramp: float  # s, the reference ramp duration

    def time_to(self, fraction: float, opened: float, closed: float) -> float:
        """Return the time from motion onset until ``fraction`` of the stroke."""
        start = self.samples[0][0]
        level = opened + fraction * (closed - opened)
        direction = 1.0 if closed > opened else -1.0
        return next(t for t, _, pos in self.samples if (pos - level) * direction >= 0) - start

    def tracking_error(self) -> float:
        """Return the largest |reference - position| during the ramp."""
        start = self.samples[0][0]
        return max(abs(ref - pos) for t, ref, pos in self.samples if t - start <= self.ramp)


def _stroke(gripper: str, start: float, target: float, speed: float, tmp_path: Path) -> Stroke:
    joint = scenes.GRIPPERS[gripper].actuator
    gains = load_gains(CONFIG / gripper / 'pids.yaml', joint)
    with scenes.headless_scene(gripper, None, tmp_path, MJCF, 'force_pid') as sim:
        controller = RampController(sim, joint, gains)
        # Move to the start at the maximum speed and settle there. (Faster
        # than the configured range, the Franka fingers interpenetrate and
        # lock when they meet.)
        fastest = max(SPEEDS[gripper])
        controller.move(start, fastest, abs(start - controller.position()) / fastest + 0.5)
        ramp = abs(target - start) / speed
        return Stroke(controller.move(target, speed, ramp + SETTLE), ramp)


def _first_contact(gripper: str, speed: float, tmp_path: Path) -> tuple[float, float, float]:
    """Close on the object; return (time after onset, position, tracking error)."""
    joint = scenes.GRIPPERS[gripper].actuator
    root = scenes.GRIPPERS[gripper].root_body
    opened, closed = STROKE[gripper]
    gains = load_gains(CONFIG / gripper / 'pids.yaml', joint)
    with scenes.headless_scene(gripper, OBJECT, tmp_path, MJCF, 'force_pid') as sim:
        controller = RampController(sim, joint, gains)
        controller.move(opened, 1.0, 0.5)
        assert not object_contact_forces(sim.model, sim.data, 'object', root)
        start = sim.time
        lag = 0.0
        ramp = abs(closed - opened) / speed
        for t, reference, position in controller.ramp(closed, speed, ramp + SETTLE):
            if object_contact_forces(sim.model, sim.data, 'object', root):
                return t - start, position, lag
            lag = max(lag, abs(reference - position))
    raise AssertionError(f'{gripper} never touched {OBJECT}')


@pytest.mark.parametrize('gripper', sorted(SPEEDS))
@pytest.mark.parametrize('direction', ['closing', 'opening'])
def test_stroke_duration_follows_the_speed(gripper: str, direction: str, tmp_path: Path) -> None:
    opened, closed = STROKE[gripper]
    start, target = (opened, closed) if direction == 'closing' else (closed, opened)
    durations = []
    for speed in SPEEDS[gripper]:
        stroke = _stroke(gripper, start, target, speed, tmp_path)
        duration = stroke.time_to(0.9, start, target)
        # Motion onset to 90 % of the stroke: 0.9 x stroke / speed, within
        # two control periods plus 5 %.
        ideal = 0.9 * abs(target - start) / speed
        assert duration == pytest.approx(ideal, abs=0.02 + 0.05 * ideal), (speed, duration)
        durations.append(duration)
    assert durations[0] > durations[1] > durations[2]


@pytest.mark.parametrize('gripper', sorted(SPEEDS))
def test_displacement_tracks_the_reference(gripper: str, tmp_path: Path) -> None:
    opened, closed = STROKE[gripper]
    full = abs(closed - opened)
    for speed in SPEEDS[gripper]:
        stroke = _stroke(gripper, opened, closed, speed, tmp_path)
        # Displacement over time at quarters of the ramp: v * t within 3 % of
        # the stroke; tracking error during the ramp below 6 % of the stroke.
        start = stroke.samples[0][0]
        for quarter in (0.25, 0.5, 0.75):
            t, _, position = min(
                stroke.samples, key=lambda s: abs(s[0] - start - quarter * stroke.ramp)
            )
            moved = abs(position - opened)
            assert moved == pytest.approx(speed * (t - start), abs=0.03 * full), (speed, quarter)
        assert stroke.tracking_error() < 0.06 * full, speed
        # Reached and held at the end.
        assert abs(stroke.samples[-1][2] - closed) < 0.01 * full


@pytest.mark.parametrize('gripper', sorted(SPEEDS))
def test_first_contact_time_follows_the_speed(gripper: str, tmp_path: Path) -> None:
    opened, _ = STROKE[gripper]
    contacts = [_first_contact(gripper, speed, tmp_path) for speed in SPEEDS[gripper]]
    times = [time for time, _, _ in contacts]
    assert times[0] > times[1] > times[2]
    positions = [position for _, position, _ in contacts]
    full = abs(STROKE[gripper][1] - opened)
    # The object is met at the same finger position at every speed.
    assert max(positions) - min(positions) < 0.03 * full
    for speed, (time, position, lag) in zip(SPEEDS[gripper], contacts, strict=True):
        # Contact when the reference has travelled the distance to the object
        # plus the tracking lag, within one control period.
        expected = abs(position - opened) / speed
        assert time == pytest.approx(expected, abs=lag / speed + 0.02), (speed, time, expected)

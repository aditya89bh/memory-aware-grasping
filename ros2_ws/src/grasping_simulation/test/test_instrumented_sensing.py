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
"""The experimental instrumented-gripper configuration (fingertip touch sensors)."""

from pathlib import Path
import random

from grasping_simulation import instrumented, scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.force_control import load_gains, RampController
from grasping_simulation.headless import HeadlessSimulation
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
MJCF = PACKAGE / 'mjcf'
CLOSED = {'franka_hand': 0.0, 'robotiq_2f85': 0.8}
SPEED = {'franka_hand': 0.05, 'robotiq_2f85': 1.0}
GRIPPERS = sorted(scenes.GRIPPERS)


def _close(gripper: str, tmp_path: Path, instrumented_: bool) -> HeadlessSimulation:
    sim = scenes.headless_scene(
        gripper, 'cylinder_d50', tmp_path, MJCF, 'force_pid', instrumented=instrumented_
    )
    actuator = scenes.GRIPPERS[gripper].actuator
    gains = load_gains(PACKAGE / 'config' / gripper / 'pids.yaml', actuator)
    controller = RampController(sim, actuator, gains)
    controller.move(CLOSED[gripper], SPEED[gripper], 1.5)
    return sim


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_sensors_are_off_by_default(gripper: str, tmp_path: Path) -> None:
    with scenes.headless_scene(gripper, 'cylinder_d50', tmp_path, MJCF, 'force_pid') as sim:
        assert sim.model.nsensor == 0
    with scenes.headless_scene(
        gripper, 'cylinder_d50', tmp_path, MJCF, 'force_pid', instrumented=True
    ) as sim:
        assert sim.model.nsensor == 2  # one touch sensor per finger


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_sensors_do_not_change_the_physics(gripper: str, tmp_path: Path) -> None:
    plain = _close(gripper, tmp_path / 'plain', False)
    with_sensors = _close(gripper, tmp_path / 'instrumented', True)
    try:
        assert np.array_equal(plain.data.qpos, with_sensors.data.qpos)
    finally:
        plain.close()
        with_sensors.close()


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_pads_sense_a_grasped_object(gripper: str, tmp_path: Path) -> None:
    sim = _close(gripper, tmp_path, True)
    try:
        readings = instrumented.touch(sim.model, sim.data, gripper)
        truth = object_contact_forces(
            sim.model, sim.data, 'object', scenes.GRIPPERS[gripper].root_body
        )
        assert set(readings) == set(instrumented.TOUCH_SITES[gripper])
        assert all(value > 0.1 for value in readings.values()), readings
        # Each pad senses its own body's contact force with the object (the
        # Robotiq also touches the object with links outside the pads).
        for body, value in readings.items():
            assert value == pytest.approx(truth[body], rel=0.05), body
    finally:
        sim.close()


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_pads_read_nothing_when_open(gripper: str, tmp_path: Path) -> None:
    with scenes.headless_scene(
        gripper, 'cylinder_d50', tmp_path, MJCF, 'force_pid', instrumented=True
    ) as sim:
        sim.step_for(0.2)
        assert all(v == 0.0 for v in instrumented.touch(sim.model, sim.data, gripper).values())


def test_the_actuator_effort_is_the_controller_output(tmp_path: Path) -> None:
    sim = _close('robotiq_2f85', tmp_path, True)
    try:
        effort = instrumented.actuator_effort(sim.data, 'left_driver_joint')
        # The actuator applies its control minus a velocity bias (MJCF biasprm):
        # at rest, the controller's output.
        assert effort == pytest.approx(
            float(sim.data.actuator('left_driver_joint').ctrl[0]), rel=0.01
        )
        assert 0.0 < effort <= 5.0  # N*m, within the MJCF force range
    finally:
        sim.close()


def test_the_touch_model_is_exact_by_default() -> None:
    rng = random.Random(0)
    assert instrumented.TouchModel().sensed(1.234, rng) == 1.234
    assert instrumented.TouchModel(resolution_n=0.5).sensed(1.234, rng) == 1.0
    assert instrumented.TouchModel(noise_std_n=1.0).sensed(0.0, rng) >= 0.0  # never negative
    model = instrumented.TouchModel(threshold_n=0.2)
    assert not model.in_contact(0.1, rng)
    assert model.in_contact(0.3, rng)

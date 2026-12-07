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
Rigid-object contact of the Franka hand (MuJoCo Python bindings).

For every shared grasp test object: the closing fingers stop at the object,
both fingers press on it with the force the position servo produces, the
object is not pushed off centre, and it stays held when its pedestal is
removed. Results are documented in docs/simulation/franka-hand.md.
"""

from pathlib import Path

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.headless import HeadlessSimulation
import numpy as np
from numpy.typing import NDArray
import pytest

MJCF = Path(__file__).resolve().parents[1] / 'mjcf'
GRIPPER = 'franka_hand'
KP = 100.0  # N/m on the tendon (mean finger position), hand_ros2_control.xml
FINGERS = ('finger_joint1', 'finger_joint2')


def _close(object_name: str, directory: Path) -> tuple[HeadlessSimulation, NDArray[np.float64]]:
    sim = scenes.headless_scene(GRIPPER, object_name, directory, MJCF)
    start = sim.data.body('object').xpos.copy()
    sim.data.actuator('finger_joint1').ctrl[0] = 0.0
    sim.step_for(1.5)
    return sim, start


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_fingers_stop_at_the_object(object_name: str, tmp_path: Path) -> None:
    sim, _ = _close(object_name, tmp_path)
    half_width = scenes.OBJECTS[object_name].width / 2
    with sim:
        positions = [float(sim.data.joint(joint).qpos[0]) for joint in FINGERS]
        for position in positions:
            # Soft contact: the pads penetrate the object by about 0.2 mm.
            assert half_width - 5e-4 < position < half_width, positions
        assert abs(positions[0] - positions[1]) < 1e-4


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_both_fingers_press_with_the_servo_force(object_name: str, tmp_path: Path) -> None:
    sim, start = _close(object_name, tmp_path)
    with sim:
        forces = object_contact_forces(sim.model, sim.data, 'object', 'hand')
        assert set(forces) == {'left_finger', 'right_finger'}, forces
        # At rest the servo pulls the tendon (mean finger position q) towards
        # ctrl 0 with KP * q; the tendon splits it equally over the fingers.
        mean = float(np.mean([sim.data.joint(joint).qpos[0] for joint in FINGERS]))
        expected = KP * mean / 2
        for finger, force in forces.items():
            assert force == pytest.approx(expected, rel=0.05), (finger, force, expected)
        # The symmetric grasp does not push the object off centre.
        shift = sim.data.body('object').xpos - start
        assert np.linalg.norm(shift[:2]) < 5e-4
        assert abs(shift[2]) < 5e-4


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_object_is_held_without_its_pedestal(object_name: str, tmp_path: Path) -> None:
    sim, _ = _close(object_name, tmp_path)
    with sim:
        pedestal = sim.model.geom('pedestal').id
        sim.model.geom_contype[pedestal] = 0
        sim.model.geom_conaffinity[pedestal] = 0
        height = float(sim.data.body('object').xpos[2])
        sim.step_for(2.0)
        # Friction (coefficient 1) on two pads carries the weight; the soft
        # contact model lets the object creep by about 0.1 mm.
        assert height - float(sim.data.body('object').xpos[2]) < 1e-3
        assert object_contact_forces(sim.model, sim.data, 'object', 'hand')

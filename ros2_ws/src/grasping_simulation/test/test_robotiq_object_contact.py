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
Rigid-object contact of the Robotiq 2F-85 (MuJoCo Python bindings).

For every shared grasp test object, closing fully (driver goal 0.8 rad):
where the linkage stops, which links touch the object, whether the pads stay
parallel, how the object is loaded and whether it is held when its pedestal
is removed. Results are documented in docs/simulation/robotiq-2f85.md.
"""

from pathlib import Path

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.headless import HeadlessSimulation
import numpy as np
import pytest

MJCF = Path(__file__).resolve().parents[1] / 'mjcf'
GRIPPER = 'robotiq_2f85'
PADS_MEET = 0.781  # rad, driver angle at which the empty pads touch
PAD_BODIES = {'left_pad', 'right_pad'}
SPRING_LINKS = {'left_spring_link', 'right_spring_link'}

# Measured on the pinned model (MuJoCo 3.12.0): driver angle at rest on the
# object, and the links in contact with it.
EXPECTED = {
    'cylinder_d30': (0.536, PAD_BODIES | SPRING_LINKS),
    'cube_40': (0.446, PAD_BODIES),
    'cylinder_d50': (0.340, PAD_BODIES | SPRING_LINKS),
    'cylinder_d70': (0.149, PAD_BODIES | SPRING_LINKS),
}
# Objects that also touch the inner (spring) links with a substantial force
# slip slowly once the pedestal is removed.
SLIPPING = {'cylinder_d50', 'cylinder_d70'}


def _close(object_name: str, directory: Path) -> HeadlessSimulation:
    sim = scenes.headless_scene(GRIPPER, object_name, directory, MJCF)
    sim.data.actuator('left_driver_joint').ctrl[0] = 0.8
    sim.step_for(3.0)
    return sim


def _joint(sim: HeadlessSimulation, name: str) -> float:
    return float(sim.data.joint(name).qpos[0])


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_linkage_stops_at_the_object(object_name: str, tmp_path: Path) -> None:
    driver_at_rest, touching = EXPECTED[object_name]
    with _close(object_name, tmp_path) as sim:
        left, right = _joint(sim, 'left_driver_joint'), _joint(sim, 'right_driver_joint')
        assert left == pytest.approx(driver_at_rest, abs=0.01)
        assert left < PADS_MEET
        assert abs(left - right) < 1e-3
        forces = object_contact_forces(sim.model, sim.data, 'object', 'base_mount')
        assert {body for body, force in forces.items() if force > 0.5} == touching, forces
        # The actuator saturates at its force limit (5 N) while squeezing.
        assert abs(float(sim.data.actuator_force[0])) == pytest.approx(5.0, abs=1e-6)


def test_wider_objects_stop_the_linkage_earlier(tmp_path: Path) -> None:
    by_width = sorted(scenes.OBJECTS, key=lambda name: scenes.OBJECTS[name].width)
    drivers = []
    for object_name in by_width:
        with _close(object_name, tmp_path) as sim:
            drivers.append(_joint(sim, 'left_driver_joint'))
    assert drivers == sorted(drivers, reverse=True)


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_pads_squeeze_symmetrically(object_name: str, tmp_path: Path) -> None:
    with _close(object_name, tmp_path) as sim:
        forces = object_contact_forces(sim.model, sim.data, 'object', 'base_mount')
        left, right = forces['left_pad'], forces['right_pad']
        # The linkage multiplies the 5 N actuator force to 33-43 N per pad.
        assert 30.0 < left < 45.0
        assert left == pytest.approx(right, rel=0.01)
        # Not pushed sideways. (It is pushed down into the pedestal; see
        # test_closing_loads_the_pedestal.)
        assert np.linalg.norm(sim.data.body('object').xpos[:2]) < 5e-4


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_closing_loads_the_pedestal(object_name: str, tmp_path: Path) -> None:
    start = scenes.GRIPPERS[GRIPPER].grasp_height
    with _close(object_name, tmp_path) as sim:
        # The closing pads push the object down: the pedestal (soft contact)
        # carries far more than the object's weight and yields by 0.5-3 mm.
        sink = start - float(sim.data.body('object').xpos[2])
        assert 5e-4 < sink < 3e-3, sink


@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_object_without_its_pedestal(object_name: str, tmp_path: Path) -> None:
    with _close(object_name, tmp_path) as sim:
        pedestal = sim.model.geom('pedestal').id
        sim.model.geom_contype[pedestal] = 0
        sim.model.geom_conaffinity[pedestal] = 0
        height = float(sim.data.body('object').xpos[2])
        sim.step_for(4.0)
        drop = height - float(sim.data.body('object').xpos[2])
        assert object_contact_forces(sim.model, sim.data, 'object', 'base_mount')
        if object_name in SLIPPING:
            # Held, but slipping slowly: 1-5 mm in 4 s.
            assert 1e-3 < drop < 5e-3, drop
        else:
            assert drop < 5e-4, drop

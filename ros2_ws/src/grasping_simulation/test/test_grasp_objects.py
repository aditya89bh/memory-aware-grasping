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
Shared grasp test objects and the scenes that place them in each gripper.

Checks, with the MuJoCo Python bindings, that every object has the declared
geometry and mass, and that every gripper/object scene composed by
grasping_simulation.scenes starts with the gripper open and free of contact
with the object, and that the object rests stably on its pedestal.
"""

from pathlib import Path
import xml.etree.ElementTree as ElementTree

from grasping_simulation import scenes
from grasping_simulation.headless import HeadlessSimulation
import mujoco
import numpy as np
import pytest
import xacro

PACKAGE = Path(__file__).resolve().parents[1]
MJCF = PACKAGE / 'mjcf'

# Open configuration in each gripper's ROS 2 scene (joint name -> position),
# as set by the initial_value of the ros2_control state interfaces.
OPEN = {
    'franka_hand': {'finger_joint1': 0.04, 'finger_joint2': 0.04},
    'robotiq_2f85': {},  # opens at the MuJoCo default, driver 0 rad
}
GRIPPER_BODIES = {'franka_hand': ('hand',), 'robotiq_2f85': ('base_mount',)}


def _simulation(gripper: str, object_name: str, directory: Path) -> HeadlessSimulation:
    sim = HeadlessSimulation(scenes.write_scene(gripper, object_name, directory, MJCF))
    for joint, position in OPEN[gripper].items():
        sim.data.joint(joint).qpos[0] = position
    for actuator in range(sim.model.nu):
        # Hold the open position.
        joint_name = sim.model.actuator(actuator).name
        sim.data.ctrl[actuator] = OPEN[gripper].get(joint_name, 0.0)
    mujoco.mj_forward(sim.model, sim.data)
    return sim


def _subtree_bodies(model: mujoco.MjModel, root: str) -> set[int]:
    root_id = model.body(root).id
    return {
        body
        for body in range(model.nbody)
        if body == root_id or _is_descendant(model, body, root_id)
    }


def _is_descendant(model: mujoco.MjModel, body: int, ancestor: int) -> bool:
    while body != 0:
        body = int(model.body_parentid[body])
        if body == ancestor:
            return True
    return False


def _object_gripper_contacts(sim: HeadlessSimulation, gripper: str) -> int:
    model, data = sim.model, sim.data
    gripper_bodies: set[int] = set()
    for root in GRIPPER_BODIES[gripper]:
        gripper_bodies |= _subtree_bodies(model, root)
    object_id = model.body('object').id
    count = 0
    for contact in data.contact[: data.ncon]:
        bodies = {int(model.geom_bodyid[contact.geom1]), int(model.geom_bodyid[contact.geom2])}
        if object_id in bodies and bodies & gripper_bodies:
            count += 1
    return count


@pytest.mark.parametrize('name', sorted(scenes.OBJECTS))
def test_object_geometry_and_mass(name: str) -> None:
    declared = scenes.OBJECTS[name]
    model = mujoco.MjModel.from_xml_path(str(MJCF / 'objects' / declared.file))
    body = model.body('object')
    assert model.nbody == 2 and model.ngeom == 1
    assert model.joint('object_joint').type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert body.mass[0] == pytest.approx(declared.mass)
    geom = model.geom('object_geom')
    size = geom.size
    if geom.type[0] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        width, height = 2 * size[0], 2 * size[1]
    else:
        assert geom.type[0] == mujoco.mjtGeom.mjGEOM_BOX
        assert size[0] == size[1], 'boxes are square in plan view'
        width, height = 2 * size[0], 2 * size[2]
    assert width == pytest.approx(declared.width)
    assert height == pytest.approx(declared.height)


def test_unknown_names_are_rejected() -> None:
    with pytest.raises(ValueError, match='unknown gripper'):
        scenes.scene_xml('no_gripper', 'cylinder_d30', MJCF)
    with pytest.raises(ValueError, match='unknown object'):
        scenes.scene_xml('franka_hand', 'no_object', MJCF)


def test_franka_ros2_description_starts_open() -> None:
    description = xacro.process_file(str(PACKAGE / 'urdf' / 'franka_hand.urdf.xacro')).toxml()
    root = ElementTree.fromstring(description)
    initial = {
        joint.get('name'): float(param.text or 'nan')
        for joint in root.iter('joint')
        for param in joint.iter('param')
        if param.get('name') == 'initial_value'
    }
    assert initial == OPEN['franka_hand']


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_object_starts_free_between_open_fingers(
    gripper: str, object_name: str, tmp_path: Path
) -> None:
    sim = _simulation(gripper, object_name, tmp_path)
    try:
        start = sim.data.body('object').xpos.copy()
        np.testing.assert_allclose(start, [0.0, 0.0, scenes.GRIPPERS[gripper].grasp_height])
        assert _object_gripper_contacts(sim, gripper) == 0
        sim.step_for(4.0)
        assert _object_gripper_contacts(sim, gripper) == 0
        # Rests on the pedestal: at most a little penetration settling, no
        # drift and no tilt. (Flat-on-flat contact leaves an angular velocity
        # jitter of up to about 0.03 rad/s that does not move the object.)
        np.testing.assert_allclose(sim.data.body('object').xpos, start, atol=1e-3)
        quaternion = sim.data.joint('object_joint').qpos[3:7]
        tilt = 2 * np.arccos(min(1.0, abs(float(quaternion[0]))))
        assert tilt < np.radians(0.1)
    finally:
        sim.close()


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
def test_scene_includes_unmodified_gripper_scene(gripper: str) -> None:
    text = scenes.scene_xml(gripper, 'cylinder_d30', MJCF)
    assert f'<include file="{(MJCF / scenes.GRIPPERS[gripper].scene).resolve()}"/>' in text

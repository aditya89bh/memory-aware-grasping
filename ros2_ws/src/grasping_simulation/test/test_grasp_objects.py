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
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.headless import HeadlessSimulation
import mujoco
import numpy as np
import pytest
import xacro

PACKAGE = Path(__file__).resolve().parents[1]
MJCF = PACKAGE / 'mjcf'


def _object_gripper_contacts(sim: HeadlessSimulation, gripper: str) -> int:
    root = scenes.GRIPPERS[gripper].root_body
    return len(object_contact_forces(sim.model, sim.data, 'object', root))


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
    assert initial == dict(scenes.GRIPPERS['franka_hand'].open_positions)


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_object_starts_free_between_open_fingers(
    gripper: str, object_name: str, tmp_path: Path
) -> None:
    sim = scenes.headless_scene(gripper, object_name, tmp_path, MJCF)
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


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('object_name', sorted(scenes.OBJECTS))
def test_removable_support_holds_the_object_like_the_pedestal(
    gripper: str, object_name: str, tmp_path: Path
) -> None:
    # Evaluation scenes (evaluator_tools): the pedestal is a free body of the
    # same shape, so the object starts and rests as on the static pedestal.
    sim = scenes.headless_scene(gripper, object_name, tmp_path, MJCF, removable_support=True)
    try:
        height = scenes.pedestal_height(
            gripper, object_name, MJCF.parent / 'config' / 'object_library.yaml'
        )
        assert sim.model.joint(scenes.SUPPORT_JOINT).type == mujoco.mjtJoint.mjJNT_FREE
        np.testing.assert_allclose(sim.data.body(scenes.SUPPORT_BODY).xpos, [0.0, 0.0, height / 2])
        start = sim.data.body('object').xpos.copy()
        np.testing.assert_allclose(start, [0.0, 0.0, scenes.GRIPPERS[gripper].grasp_height])
        sim.step_for(4.0)
        assert _object_gripper_contacts(sim, gripper) == 0
        np.testing.assert_allclose(sim.data.body('object').xpos, start, atol=1e-3)
        np.testing.assert_allclose(
            sim.data.body(scenes.SUPPORT_BODY).xpos, [0.0, 0.0, height / 2], atol=1e-3
        )
    finally:
        sim.close()


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
def test_anchored_support_keeps_an_off_centre_sphere_in_place(
    gripper: str, tmp_path: Path
) -> None:
    # Scenario v2: on the free support a sphere placed 2 mm off centre rolls
    # away within seconds (the support sinks and tilts); the anchored support
    # keeps it within 0.5 mm, as the static pedestal does.
    name = 'sph_s040_h040_m0100_f080'
    moved = {}
    for support in scenes.SUPPORTS:
        sim = scenes.headless_scene(
            gripper, name, tmp_path / support, MJCF, removable_support=True, support=support
        )
        try:
            sim.data.joint('object_joint').qpos[:2] += 0.002
            mujoco.mj_forward(sim.model, sim.data)
            start = sim.data.body('object').xpos.copy()
            sim.step_for(4.0)
            moved[support] = float(np.linalg.norm(sim.data.body('object').xpos - start))
        finally:
            sim.close()
    assert moved['anchored'] < 0.0005
    assert moved['free'] > 0.01


def test_anchored_support_stores_no_momentum_from_a_push(tmp_path: Path) -> None:
    # A finger pushing on the anchored support must not leave it moving once
    # the push ends: with inertia alone (armature 1000, the first 03D v2 run)
    # momentum accumulated from finger contact threw objects out of Franka
    # grasps. Joint damping dissipates it instead.
    sim = scenes.headless_scene(
        'franka_hand', 'cylinder_d30', tmp_path, MJCF, removable_support=True, support='anchored'
    )
    try:
        body = sim.model.body(scenes.SUPPORT_BODY).id
        start = sim.data.body(scenes.SUPPORT_BODY).xpos.copy()
        sim.data.xfrc_applied[body, 0] = 10.0  # N, more than the grasp forces
        sim.step_for(0.5)
        sim.data.xfrc_applied[body, :] = 0.0
        sim.step_for(0.1)
        dofadr = sim.model.joint(scenes.SUPPORT_JOINT).dofadr[0]
        linear = slice(dofadr, dofadr + 3)
        speed = float(np.linalg.norm(sim.data.qvel[linear]))
        moved = float(np.linalg.norm(sim.data.body(scenes.SUPPORT_BODY).xpos - start))
    finally:
        sim.close()
    assert speed < 1e-4  # m/s
    assert moved < 0.001  # m


def test_unknown_support_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match='unknown support'):
        scenes.scene_xml('franka_hand', 'cylinder_d30', MJCF, removable_support=True, support='x')

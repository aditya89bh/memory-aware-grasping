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

"""The object library: declaration, deterministic generation and scenes."""

from dataclasses import replace
import math
from pathlib import Path
from typing import Any

from grasping_simulation import object_library, scenes
from grasping_simulation.contacts import object_contact_forces
import mujoco
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
MJCF = PACKAGE / 'mjcf'
CONFIG = PACKAGE / 'config' / 'object_library.yaml'
LIBRARY = object_library.load_library(CONFIG)


def test_the_committed_files_are_the_generated_ones() -> None:
    directory = object_library.output_directory(LIBRARY, MJCF)
    assert object_library.check(LIBRARY, directory) == []


def test_generation_is_deterministic() -> None:
    again = object_library.load_library(CONFIG)
    assert object_library.generated_files(again) == object_library.generated_files(LIBRARY)


def test_names_encode_the_parameters() -> None:
    assert object_library.object_name('cyl', 0.025, 0.06, 0.05, 0.5) == 'cyl_s025_h060_m0050_f050'
    for spec in LIBRARY.objects:
        assert spec.name == object_library.object_name(
            spec.family, spec.size, spec.height, spec.mass, spec.friction
        )


def test_original_objects_are_not_part_of_the_library() -> None:
    assert not set(scenes.OBJECTS) & set(LIBRARY.names)
    assert sorted(scenes.OBJECTS) == ['cube_40', 'cylinder_d30', 'cylinder_d50', 'cylinder_d70']


def test_limits_are_enforced() -> None:
    spec = LIBRARY.objects[0]
    assert object_library.validate(spec, LIBRARY.limits) == []
    too_wide = replace(spec, size=0.08)
    assert 'width' in object_library.validate(too_wide, LIBRARY.limits)[0]
    slippery = replace(spec, friction=0.1)
    assert 'friction' in object_library.validate(slippery, LIBRARY.limits)[0]
    diagonal = replace(spec, shape='box_diagonal', size=0.05)
    assert diagonal.width == pytest.approx(0.05 * math.sqrt(2))
    assert 'width' in object_library.validate(diagonal, LIBRARY.limits)[0]


def test_a_wrong_schema_is_refused(tmp_path: Path) -> None:
    path = tmp_path / 'library.yaml'
    path.write_text('schema: other/1\n', encoding='utf-8')
    with pytest.raises(ValueError, match='schema'):
        object_library.load_library(path)


@pytest.mark.parametrize('name', LIBRARY.names)
def test_object_geometry_mass_and_contact(name: str) -> None:
    spec = LIBRARY.get(name)
    path = object_library.output_directory(LIBRARY, MJCF) / f'{name}.xml'
    model = mujoco.MjModel.from_xml_path(str(path))
    assert model.nbody == 2 and model.ngeom == 1
    assert model.joint('object_joint').type[0] == mujoco.mjtJoint.mjJNT_FREE
    assert model.body('object').mass[0] == pytest.approx(spec.mass)
    geom = model.geom('object_geom')
    assert geom.friction[0] == pytest.approx(spec.friction)
    assert geom.priority[0] == object_library.PRIORITY
    # The extent across the closing (y) direction and the height, from the
    # geom's bounding box in the body frame.
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    corners = _corners(model, data)
    assert np.ptp(corners[:, 1]) == pytest.approx(spec.width, rel=1e-3)
    assert np.ptp(corners[:, 2]) == pytest.approx(spec.height, rel=1e-3)


def _corners(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray[Any, Any]:
    """Return points on the geom's surface extremes (world frame), per shape."""
    geom = model.geom('object_geom')
    size = geom.size
    rotation = data.geom('object_geom').xmat.reshape(3, 3)
    kind = geom.type[0]
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        local = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * size
    elif kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        local = np.vstack([np.eye(3), -np.eye(3)]) * size[0]
    else:
        radius = size[0]
        half = size[1] + (radius if kind == mujoco.mjtGeom.mjGEOM_CAPSULE else 0.0)
        local = np.array(
            [
                [radius, 0, 0],
                [-radius, 0, 0],
                [0, radius, 0],
                [0, -radius, 0],
                [0, 0, half],
                [0, 0, -half],
            ]
        )
    points: np.ndarray[Any, Any] = local @ rotation.T
    return points


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
def test_library_objects_compose_into_scenes(gripper: str, tmp_path: Path) -> None:
    name = LIBRARY.names[0]
    declared = scenes.find_object(name, CONFIG)
    assert declared.file == f'{LIBRARY.directory}/{name}.xml'
    sim = scenes.headless_scene(gripper, name, tmp_path, MJCF)
    try:
        start = sim.data.body('object').xpos.copy()
        np.testing.assert_allclose(start, [0.0, 0.0, scenes.GRIPPERS[gripper].grasp_height])
        root = scenes.GRIPPERS[gripper].root_body
        assert object_contact_forces(sim.model, sim.data, 'object', root) == {}
    finally:
        sim.close()


def test_unknown_objects_are_refused() -> None:
    with pytest.raises(ValueError, match='unknown object'):
        scenes.find_object('no_object', CONFIG)


# Simulation stability of every library object (development, validation and
# reserved alike): numerical checks only. No grasp outcome, retention or
# controller performance is computed here, so that no controller choice can
# be made against the reserved evaluation objects.


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('name', LIBRARY.names)
def test_object_rests_on_its_pedestal(gripper: str, name: str, tmp_path: Path) -> None:
    sim = scenes.headless_scene(gripper, name, tmp_path, MJCF)
    try:
        root = scenes.GRIPPERS[gripper].root_body
        start = sim.data.body('object').xpos.copy()
        assert object_contact_forces(sim.model, sim.data, 'object', root) == {}
        sim.step_for(4.0)
        assert object_contact_forces(sim.model, sim.data, 'object', root) == {}
        np.testing.assert_allclose(sim.data.body('object').xpos, start, atol=1e-3)
        quaternion = sim.data.joint('object_joint').qpos[3:7]
        assert 2 * np.arccos(min(1.0, abs(float(quaternion[0])))) < np.radians(0.1)
    finally:
        sim.close()


SQUEEZE = {  # gripper: (closed position, default speed), config/grippers.yaml
    'franka_hand': (0.0, 0.05),
    'robotiq_2f85': (0.8, 1.0),
}


@pytest.mark.parametrize('gripper', sorted(scenes.GRIPPERS))
@pytest.mark.parametrize('name', LIBRARY.names)
def test_squeezing_is_numerically_stable(gripper: str, name: str, tmp_path: Path) -> None:
    from grasping_simulation.force_control import load_gains, RampController

    sim = scenes.headless_scene(gripper, name, tmp_path, MJCF, 'force_pid')
    try:
        actuator = scenes.GRIPPERS[gripper].actuator
        gains = load_gains(PACKAGE / 'config' / gripper / 'pids.yaml', actuator)
        controller = RampController(sim, actuator, gains)
        closed, speed = SQUEEZE[gripper]
        deepest = 0.0
        for _ in controller.ramp(closed, speed, 2.0):  # raises if the simulation diverges
            for index in range(sim.data.ncon):
                deepest = min(deepest, float(sim.data.contact[index].dist))
        # Momentary penetration up to 2.5 mm was measured when a light,
        # low-friction cylinder is squeezed out of the Franka's grasp.
        assert deepest > -5e-3, f'penetration {deepest * 1000:.2f} mm'
        assert np.all(np.isfinite(sim.data.qpos))
        assert np.all(np.isfinite(sim.data.qvel))
    finally:
        sim.close()

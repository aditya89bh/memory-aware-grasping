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

"""Tests for the shared minimal MuJoCo world."""

from pathlib import Path

import mujoco
import numpy as np
import pytest

WORLD = Path(__file__).resolve().parents[1] / 'mjcf' / 'world.xml'


@pytest.fixture(scope='module')
def model() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_path(str(WORLD))


def test_physics_options(model: mujoco.MjModel) -> None:
    assert model.opt.timestep == pytest.approx(0.002)
    assert model.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    assert model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC
    np.testing.assert_allclose(model.opt.gravity, [0.0, 0.0, -9.81])


def test_world_contents(model: mujoco.MjModel) -> None:
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    assert floor >= 0
    assert model.geom_type[floor] == mujoco.mjtGeom.mjGEOM_PLANE
    assert model.nlight >= 1
    for camera in ('overview', 'front', 'side'):
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera) >= 0


def test_initialisation_is_deterministic(model: mujoco.MjModel) -> None:
    first = mujoco.MjData(model)
    second = mujoco.MjData(model)
    for data in (first, second):
        mujoco.mj_resetData(model, data)
        for _ in range(100):
            mujoco.mj_step(model, data)
    assert first.time == second.time
    np.testing.assert_array_equal(first.qpos, second.qpos)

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

"""Tests for headless MuJoCo execution."""

import os
from pathlib import Path

from grasping_simulation.headless import (
    HeadlessSimulation,
    SimulationClosedError,
    SimulationDivergedError,
    SimulationInitError,
)
import numpy as np
import pytest

MJCF = Path(__file__).resolve().parents[1] / 'mjcf'

_PENDULUM = """
<mujoco>
  <include file="{world}"/>
  <worldbody>
    <body name="pendulum" pos="0 0 0.5">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.01" mass="0.1"/>
    </body>
  </worldbody>
  <keyframe>
    <key name="raised" qpos="1.0"/>
  </keyframe>
</mujoco>
"""


@pytest.fixture
def pendulum_path(tmp_path: Path) -> Path:
    path = tmp_path / 'pendulum.xml'
    path.write_text(_PENDULUM.format(world=MJCF / 'world.xml'), encoding='utf-8')
    return path


def test_rendering_backend_is_configured() -> None:
    # The tests are registered with MUJOCO_GL=egl (see CMakeLists.txt).
    if not os.environ.get('DISPLAY'):
        assert os.environ.get('MUJOCO_GL') == 'egl'


def test_start_step_reset_close(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path) as sim:
        assert sim.time == 0.0
        sim.step(250)
        assert sim.time == pytest.approx(0.5)
        sim.reset()
        assert sim.time == 0.0
        assert sim.data.qpos[0] == 0.0
    with pytest.raises(SimulationClosedError):
        sim.step()


def test_close_is_idempotent(pendulum_path: Path) -> None:
    sim = HeadlessSimulation(pendulum_path)
    sim.close()
    sim.close()


def test_keyframe_initialisation(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path, keyframe='raised') as sim:
        assert sim.data.qpos[0] == 1.0
        sim.step(100)
        sim.reset()
        assert sim.data.qpos[0] == 1.0


def test_repeated_runs_are_identical(pendulum_path: Path) -> None:
    trajectories = []
    for _ in range(2):
        with HeadlessSimulation(pendulum_path, keyframe='raised') as sim:
            positions = []
            for _ in range(200):
                sim.step()
                positions.append(float(sim.data.qpos[0]))
            trajectories.append(positions)
    assert trajectories[0] == trajectories[1]


def test_step_for_duration(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path) as sim:
        sim.step_for(0.1)
        assert sim.time == pytest.approx(0.1)


def test_missing_model_file(tmp_path: Path) -> None:
    with pytest.raises(SimulationInitError, match='not found'):
        HeadlessSimulation(tmp_path / 'missing.xml')


def test_invalid_model(tmp_path: Path) -> None:
    path = tmp_path / 'broken.xml'
    path.write_text('<mujoco><worldbody><geom type="sphere"/></mujoco>', encoding='utf-8')
    with pytest.raises(SimulationInitError, match='failed to compile'):
        HeadlessSimulation(path)


def test_unknown_keyframe(pendulum_path: Path) -> None:
    with pytest.raises(SimulationInitError, match='keyframe'):
        HeadlessSimulation(pendulum_path, keyframe='nonexistent')


def test_negative_steps_rejected(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path) as sim, pytest.raises(ValueError):
        sim.step(-1)


def test_divergence_is_reported(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path) as sim:
        # Velocities above mjMAXVAL (1e10) make MuJoCo reset the state.
        sim.data.qvel[0] = 1e12
        with pytest.raises(SimulationDivergedError):
            sim.step()


def test_offscreen_render(pendulum_path: Path) -> None:
    with HeadlessSimulation(pendulum_path) as sim:
        image = sim.render('overview', width=64, height=48)
        assert image.shape == (48, 64, 3)
        assert image.dtype == np.uint8
        assert image.max() > 0
        with pytest.raises(ValueError, match='camera'):
            sim.render('no_such_camera')

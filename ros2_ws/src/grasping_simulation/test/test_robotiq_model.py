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
Mechanics of the unmodified MuJoCo Menagerie Robotiq 2F-85 model.

Characterises the vendored model (mjcf/robotiq_2f85/scene.xml) with the
MuJoCo Python bindings: actuator mapping, driver coupling, the parallel
fingertip motion in free space, the adaptive (underactuated) response to an
obstacle, timing and the actuator force limit. Results are documented in
docs/simulation/robotiq-2f85.md.
"""

import itertools
from pathlib import Path

from grasping_simulation.headless import HeadlessSimulation
import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

SCENE = Path(__file__).resolve().parents[1] / 'mjcf' / 'robotiq_2f85' / 'scene.xml'
DRIVER_RANGE = 0.8  # rad
CTRL_MAX = 255.0
FORCE_LIMIT = 5.0  # actuator forcerange on the tendon
SIDES = ('left', 'right')


@pytest.fixture
def sim() -> HeadlessSimulation:
    return HeadlessSimulation(SCENE)


def _q(data: mujoco.MjData, side: str, part: str) -> float:
    return float(data.joint(f'{side}_{part}_joint').qpos[0])


def _pad_gap(data: mujoco.MjData) -> float:
    return float(np.linalg.norm(data.geom('left_pad1').xpos - data.geom('right_pad1').xpos))


def _close(sim: HeadlessSimulation, ctrl: float, seconds: float) -> NDArray[np.float64]:
    """From the initial (open) state hold ``ctrl``; return [driver, force] per step."""
    sim.reset()
    sim.data.ctrl[0] = ctrl
    trajectory = []
    for _ in range(round(seconds / sim.model.opt.timestep)):
        sim.step()
        trajectory.append([_q(sim.data, 'right', 'driver'), sim.data.actuator(0).force[0]])
    return np.array(trajectory)


def test_ranges(sim: HeadlessSimulation) -> None:
    model = sim.model
    for side in SIDES:
        np.testing.assert_allclose(model.joint(f'{side}_driver_joint').range, [0.0, DRIVER_RANGE])
    actuator = model.actuator('fingers_actuator')
    assert actuator.trntype[0] == mujoco.mjtTrn.mjTRN_TENDON
    np.testing.assert_allclose(actuator.ctrlrange, [0.0, CTRL_MAX])
    np.testing.assert_allclose(actuator.forcerange, [-FORCE_LIMIT, FORCE_LIMIT])


@pytest.mark.parametrize('ctrl', [0.0, 63.75, 127.5, 191.25])
def test_ctrl_maps_to_driver_angle_with_spring_offset(
    sim: HeadlessSimulation, ctrl: float
) -> None:
    _close(sim, ctrl, 3.0)
    expected = ctrl / CTRL_MAX * DRIVER_RANGE
    for side in SIDES:
        error = _q(sim.data, side, 'driver') - expected
        # The spring links load the servo: steady-state offset ~0.003 rad.
        assert 0.0 < error < 0.005, (side, error)


def test_full_close_ends_with_pads_in_contact(sim: HeadlessSimulation) -> None:
    _close(sim, CTRL_MAX, 3.0)
    driver = _q(sim.data, 'right', 'driver')
    assert 0.75 < driver < DRIVER_RANGE  # measured: 0.781 rad
    pad_bodies = {sim.model.body('left_pad').id, sim.model.body('right_pad').id}
    pad_contacts = [
        c
        for c in sim.data.contact[: sim.data.ncon]
        if {sim.model.geom_bodyid[c.geom1], sim.model.geom_bodyid[c.geom2]} == pad_bodies
    ]
    assert pad_contacts


def test_drivers_are_coupled_and_fingertips_stay_parallel(sim: HeadlessSimulation) -> None:
    sim.reset()
    gaps = []
    for ctrl in np.linspace(0.0, 191.25, 6):
        sim.data.ctrl[0] = ctrl
        sim.step_for(1.0)
        drivers = [_q(sim.data, side, 'driver') for side in SIDES]
        assert abs(drivers[0] - drivers[1]) < 1e-5
        for side in SIDES:
            # Free motion: the follower counter-rotates, keeping the pads parallel.
            assert abs(_q(sim.data, side, 'follower') + _q(sim.data, side, 'driver')) < 0.03
        gaps.append(_pad_gap(sim.data))
    # Opening between the pad centres shrinks monotonically (0.093 m open).
    assert gaps[0] == pytest.approx(0.0931, abs=1e-3)
    assert all(b < a for a, b in itertools.pairwise(gaps))


def test_obstacle_produces_adaptive_finger_configuration() -> None:
    # A fixed cylinder between the proximal links, not touching them at rest.
    spec = mujoco.MjSpec.from_file(str(SCENE))
    obstacle = spec.worldbody.add_body(name='obstacle', pos=[0.0, 0.0, 0.205])
    obstacle.add_geom(
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.015, 0.03, 0.0],
        quat=[0.7071068, 0.7071068, 0, 0],
    )
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    data.ctrl[0] = CTRL_MAX
    for _ in range(1500):
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qpos))
    obstacle_id = model.body('obstacle').id
    touching = {
        model.body(
            model.geom_bodyid[c.geom2 if model.geom_bodyid[c.geom1] == obstacle_id else c.geom1]
        ).name
        for c in data.contact[: data.ncon]
        if obstacle_id in (model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2])
    }
    assert touching
    # The distal links leave the parallel configuration (|follower + driver|
    # < 0.03 rad in free motion) and differ between the sides: each finger
    # conforms independently; only the drivers are coupled.
    deviation = {
        side: abs(_q(data, side, 'follower') + _q(data, side, 'driver')) for side in SIDES
    }
    assert max(deviation.values()) > 0.3, deviation
    assert abs(_q(data, 'left', 'driver') - _q(data, 'right', 'driver')) < 1e-3


def test_timing_and_force_limit(sim: HeadlessSimulation) -> None:
    dt = sim.model.opt.timestep
    closing = _close(sim, CTRL_MAX, 2.0)
    final = closing[-1, 0]
    close_95 = np.argmax(closing[:, 0] > 0.95 * final) * dt
    assert 0.2 < close_95 < 0.35  # measured: 0.268 s
    # The tendon force saturates at the force range while moving.
    assert np.max(np.abs(closing[:, 1])) == pytest.approx(FORCE_LIMIT)
    # Opening again from closed.
    sim.data.ctrl[0] = 0.0
    opening = []
    for _ in range(1000):
        sim.step()
        opening.append(_q(sim.data, 'right', 'driver'))
    open_99 = np.argmax(np.array(opening) < 0.01 * DRIVER_RANGE) * dt
    assert 0.4 < open_99 < 0.65  # measured: 0.516 s


def test_repeated_cycles_remain_stable(sim: HeadlessSimulation) -> None:
    sim.reset()
    for cycle in range(6):
        sim.data.ctrl[0] = CTRL_MAX if cycle % 2 == 0 else 0.0
        sim.step_for(1.0)
        assert np.all(np.isfinite(sim.data.qpos))
    assert _q(sim.data, 'right', 'driver') < 0.01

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
Mechanics of the unmodified MuJoCo Menagerie Franka hand model.

Characterises the vendored model (mjcf/franka_hand/scene.xml) with the
MuJoCo Python bindings: stroke, actuator mapping, finger coupling, motion
timing and the force the actuator can produce. Results are documented in
docs/simulation/franka-hand.md.
"""

from pathlib import Path

from grasping_simulation.headless import HeadlessSimulation
import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

SCENE = Path(__file__).resolve().parents[1] / 'mjcf' / 'franka_hand' / 'scene.xml'
FINGER_STROKE_M = 0.04  # per finger; total width 0.08 m
CTRL_MAX = 255.0
KP = 100.0  # actuator biasprm[1] (on the tendon, N/m)


@pytest.fixture
def sim() -> HeadlessSimulation:
    return HeadlessSimulation(SCENE)


def _fingers(sim: HeadlessSimulation) -> NDArray[np.float64]:
    return np.array(
        [sim.data.joint('finger_joint1').qpos[0], sim.data.joint('finger_joint2').qpos[0]]
    )


def _run(
    sim: HeadlessSimulation, ctrl: float, start: float, seconds: float
) -> NDArray[np.float64]:
    """Hold ``ctrl`` from both fingers at ``start``; return finger positions per step."""
    sim.reset()
    sim.data.qpos[:] = start
    sim.data.ctrl[0] = ctrl
    trajectory = []
    for _ in range(round(seconds / sim.model.opt.timestep)):
        sim.step()
        trajectory.append(_fingers(sim))
    return np.array(trajectory)


def test_stroke_and_control_range(sim: HeadlessSimulation) -> None:
    model = sim.model
    for name in ('finger_joint1', 'finger_joint2'):
        assert model.joint(name).type[0] == mujoco.mjtJoint.mjJNT_SLIDE
        np.testing.assert_allclose(model.joint(name).range, [0.0, FINGER_STROKE_M])
    actuator = model.actuator('actuator8')
    assert actuator.trntype[0] == mujoco.mjtTrn.mjTRN_TENDON
    np.testing.assert_allclose(actuator.ctrlrange, [0.0, CTRL_MAX])
    np.testing.assert_allclose(actuator.forcerange, [-100.0, 100.0])
    # The tendon is the mean finger position: 0.5 * q1 + 0.5 * q2.
    tendon_id = model.tendon('split').id
    assert model.tendon_num[tendon_id] == 2
    first = model.tendon_adr[tendon_id]
    last = first + 2
    np.testing.assert_allclose(model.wrap_prm[first:last], [0.5, 0.5])


@pytest.mark.parametrize('ctrl', [0.0, 63.75, 127.5, 191.25, 255.0])
def test_ctrl_maps_linearly_to_finger_position(sim: HeadlessSimulation, ctrl: float) -> None:
    final = _run(sim, ctrl, start=0.02, seconds=3.0)[-1]
    expected = ctrl / CTRL_MAX * FINGER_STROKE_M
    np.testing.assert_allclose(final, [expected, expected], atol=1e-6)


def test_fingers_move_symmetrically_within_limits(sim: HeadlessSimulation) -> None:
    for ctrl, start in ((0.0, FINGER_STROKE_M), (CTRL_MAX, 0.0)):
        trajectory = _run(sim, ctrl, start=start, seconds=1.5)
        # Equality constraint couples the fingers.
        assert np.max(np.abs(trajectory[:, 0] - trajectory[:, 1])) < 1e-6
        assert np.min(trajectory) > -1e-4
        assert np.max(trajectory) < FINGER_STROKE_M + 1e-4


def test_full_close_and_open_timing(sim: HeadlessSimulation) -> None:
    dt = sim.model.opt.timestep
    closing = _run(sim, 0.0, start=FINGER_STROKE_M, seconds=2.0)[:, 0]
    opening = _run(sim, CTRL_MAX, start=0.0, seconds=2.0)[:, 0]
    # Time to cover 99 % of the stroke (measured: 0.468 s each way). The model
    # has no speed limit: speed follows from kp/kv and the finger mass.
    close_time = np.argmax(closing < 0.01 * FINGER_STROKE_M) * dt
    open_time = np.argmax(opening > 0.99 * FINGER_STROKE_M) * dt
    assert 0.3 < close_time < 0.7
    assert 0.3 < open_time < 0.7
    peak_speed = np.max(np.abs(np.diff(closing))) / dt
    assert 0.2 < peak_speed < 0.35  # measured: 0.26 m/s per finger


def test_actuator_force_is_bounded_by_position_error(sim: HeadlessSimulation) -> None:
    # Fingers held fully open while commanded closed: the largest position
    # error the model can have. The servo force is kp * error on the tendon,
    # split equally between the fingers by the tendon coefficients.
    sim.reset()
    sim.data.qpos[:] = FINGER_STROKE_M
    sim.data.ctrl[0] = 0.0
    mujoco.mj_forward(sim.model, sim.data)
    tendon_force = sim.data.actuator('actuator8').force[0]
    assert tendon_force == pytest.approx(-KP * FINGER_STROKE_M)  # -4 N
    per_finger = sim.data.qfrc_actuator[sim.model.joint('finger_joint1').dofadr[0]]
    assert per_finger == pytest.approx(-KP * FINGER_STROKE_M / 2)  # -2 N
    # forcerange (+-100 N) is therefore never reached by this actuator.
    assert abs(tendon_force) < sim.model.actuator('actuator8').forcerange[1]


def test_repeated_cycles_remain_stable(sim: HeadlessSimulation) -> None:
    sim.reset()
    for cycle in range(5):
        sim.data.ctrl[0] = CTRL_MAX if cycle % 2 == 0 else 0.0
        sim.step_for(1.0)
        assert np.all(np.isfinite(sim.data.qpos))
    np.testing.assert_allclose(_fingers(sim), [FINGER_STROKE_M, FINGER_STROKE_M], atol=1e-4)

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
Effort response of the force-actuated grippers (actuation force_pid), headless.

The position loop is the headless replica of the ROS 2 loop
(grasping_simulation.force_control), with the PID output clamp set to the
effort limit as the gripper command gateway does. Both grippers close on
``cylinder_d50`` towards the closed end, at three effort limits each, and
the test measures:

- the actuator force (it reaches the effort limit and stays within it);
- the contact force on the object (Franka: about effort / 2 per finger;
  Robotiq: increasing with effort, through the linkage);
- the finger position (the object stops the fingers at the same place;
  higher effort squeezes the soft contacts slightly more);
- object displacement while grasping (below 1 mm);
- retention: with the pedestal removed and a 5 N downward load added, a low
  effort lets the object fall and higher efforts hold it.

Contact forces and object poses are simulator ground truth, read here only to
evaluate the response.
"""

from dataclasses import dataclass
import itertools
from pathlib import Path

from grasping_simulation import scenes
from grasping_simulation.contacts import object_contact_forces
from grasping_simulation.force_control import load_gains, RampController
import numpy as np
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MJCF = PACKAGE_ROOT / 'mjcf'
CONFIG = PACKAGE_ROOT / 'config'
OBJECT = 'cylinder_d50'
# (open, closed) commanded in joint units, and the default speed.
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.8)}
SPEED = {'franka_hand': 0.05, 'robotiq_2f85': 1.0}
# Three effort limits within config/grippers.yaml: N (Franka), N*m (Robotiq).
EFFORTS = {'franka_hand': (5.0, 20.0, 60.0), 'robotiq_2f85': (0.5, 2.5, 5.0)}
HOLD = 2.0  # s after the ramp for the force to build up
LOAD = 5.0  # N downward on the object for the retention check
PADS = {'franka_hand': ('left_finger', 'right_finger'), 'robotiq_2f85': ('left_pad', 'right_pad')}


@dataclass(frozen=True)
class Grasp:
    """Measured state after closing on the object, and the retention check."""

    actuator_force: float  # magnitude, in the effort unit
    pad_forces: tuple[float, ...]  # N, normal force of each pad on the object
    position: float  # actuated joint
    displacement: float  # m, of the object while grasping
    drop: float  # m, of the object with the pedestal removed and the load added


def _grasp(gripper: str, effort: float, tmp_path: Path) -> Grasp:
    joint = scenes.GRIPPERS[gripper].actuator
    root = scenes.GRIPPERS[gripper].root_body
    opened, closed = STROKE[gripper]
    controller_gains = load_gains(CONFIG / gripper / 'pids.yaml', joint)
    with scenes.headless_scene(gripper, OBJECT, tmp_path, MJCF, 'force_pid') as sim:
        controller = RampController(sim, joint, controller_gains)
        controller.effort = effort
        controller.move(opened, SPEED[gripper], 0.5)
        start = sim.data.body('object').xpos.copy()
        speed = SPEED[gripper]
        controller.move(closed, speed, abs(closed - opened) / speed + HOLD)
        forces = object_contact_forces(sim.model, sim.data, 'object', root)
        actuator_force = abs(float(sim.data.actuator(joint).force[0]))
        pad_forces = tuple(forces.get(pad, 0.0) for pad in PADS[gripper])
        position = controller.position()
        displacement = float(np.linalg.norm(sim.data.body('object').xpos - start))
        # Retention: remove the pedestal, then pull the object down.
        pedestal = sim.model.geom('pedestal').id
        sim.model.geom_contype[pedestal] = 0
        sim.model.geom_conaffinity[pedestal] = 0
        height = float(sim.data.body('object').xpos[2])
        controller.move(closed, speed, 1.0)
        sim.data.xfrc_applied[sim.model.body('object').id, 2] = -LOAD
        controller.move(closed, speed, 1.0)
        drop = height - float(sim.data.body('object').xpos[2])
        return Grasp(actuator_force, pad_forces, position, displacement, drop)


@pytest.fixture(scope='module')
def grasps(tmp_path_factory: pytest.TempPathFactory) -> dict[str, list[Grasp]]:
    directory = tmp_path_factory.mktemp('effort')
    return {
        gripper: [_grasp(gripper, effort, directory) for effort in efforts]
        for gripper, efforts in EFFORTS.items()
    }


@pytest.mark.parametrize('gripper', sorted(EFFORTS))
def test_actuator_force_reaches_the_effort_limit(
    gripper: str, grasps: dict[str, list[Grasp]]
) -> None:
    for effort, grasp in zip(EFFORTS[gripper], grasps[gripper], strict=True):
        assert grasp.actuator_force == pytest.approx(effort, rel=0.02), effort
        # The PID output is clamped to the effort; the actuator force adds the
        # velocity damping, which is negligible once the fingers rest.
        assert grasp.actuator_force <= effort * 1.001


def test_franka_fingers_press_with_half_the_effort(grasps: dict[str, list[Grasp]]) -> None:
    # The tendon splits the actuator force equally over the two fingers.
    for effort, grasp in zip(EFFORTS['franka_hand'], grasps['franka_hand'], strict=True):
        for force in grasp.pad_forces:
            assert force == pytest.approx(effort / 2, rel=0.1), (effort, grasp.pad_forces)


def test_robotiq_pad_force_increases_with_effort(grasps: dict[str, list[Grasp]]) -> None:
    totals = [sum(grasp.pad_forces) for grasp in grasps['robotiq_2f85']]
    assert all(total > 0 for total in totals)
    assert totals[0] < totals[1] < totals[2]
    for grasp in grasps['robotiq_2f85']:
        left, right = grasp.pad_forces
        assert left == pytest.approx(right, rel=0.1)


@pytest.mark.parametrize('gripper', sorted(EFFORTS))
def test_fingers_stop_at_the_object(gripper: str, grasps: dict[str, list[Grasp]]) -> None:
    opened, closed = STROKE[gripper]
    positions = [grasp.position for grasp in grasps[gripper]]
    # Short of the closed end: the object stops the fingers.
    assert all(abs(position - closed) > 0.3 * abs(closed - opened) for position in positions)
    # Higher effort squeezes the soft contacts more, but only slightly.
    direction = 1.0 if closed > opened else -1.0
    assert all(direction * (b - a) >= -1e-4 for a, b in itertools.pairwise(positions))
    assert max(positions) - min(positions) < 0.03 * abs(closed - opened)


@pytest.mark.parametrize('gripper', sorted(EFFORTS))
def test_grasp_does_not_displace_the_object(gripper: str, grasps: dict[str, list[Grasp]]) -> None:
    for grasp in grasps[gripper]:
        assert grasp.displacement < 1e-3


@pytest.mark.parametrize('gripper', sorted(EFFORTS))
def test_low_effort_loses_the_loaded_object(gripper: str, grasps: dict[str, list[Grasp]]) -> None:
    lowest, *higher = grasps[gripper]
    assert lowest.drop > 0.02  # fell out of the fingers
    for grasp in higher:
        assert grasp.drop < 2e-3  # held, with some creep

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
Adapters against the headless model: command, execute, observe.

Deterministic (headless MuJoCo, servo models, free motion). An aperture is
translated by the adapter, the native target is applied to the model's
servo, the joint state is read back into the adapter, and the commanded,
observed and true openings are compared. Evaluator test: it reads
simulator ground truth (the pad geometry) for the comparison.
"""

from pathlib import Path
import tempfile

from grasping_control.adapters.common import JointSample, ReadingStatus
from grasping_control.adapters.franka import FINGER_JOINTS, FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_simulation import scenes
from grasping_simulation.aperture_calibration import pad_gap
from grasping_simulation.headless import HeadlessSimulation
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
MJCF = Path(__file__).resolve().parents[2] / 'grasping_simulation' / 'mjcf'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


def _settle(gripper: str, actuator: str, target: float) -> HeadlessSimulation:
    with tempfile.TemporaryDirectory() as directory:
        sim = scenes.headless_scene(gripper, None, Path(directory), MJCF)
    sim.data.actuator(actuator).ctrl[0] = target
    sim.step_for(1.5)
    return sim


def _sample(sim: HeadlessSimulation, joints: tuple[str, ...]) -> JointSample:
    positions = tuple(float(sim.data.joint(joint).qpos[0]) for joint in joints)
    return JointSample(float(sim.data.time), joints, positions)


@pytest.mark.parametrize('aperture', [0.0, 0.02, 0.05, 0.08])
def test_franka_aperture_round_trip(aperture: float) -> None:
    adapter = FrankaHandAdapter(CATALOG.get('franka_hand', 'parallel_gripper'))
    command = adapter.command(aperture)
    sim = _settle('franka_hand', command.joint, command.position)
    observation = adapter.observe(_sample(sim, FINGER_JOINTS), now=float(sim.data.time))
    reading = observation['aperture']
    assert reading.status is ReadingStatus.MEASURED
    assert reading.value == pytest.approx(aperture, abs=1e-3)
    sim.close()


@pytest.mark.parametrize('opening', [0.01, 0.03, 0.05, 0.07, 0.085])
def test_robotiq_opening_round_trip(opening: float) -> None:
    adapter = RobotiqAdapter.with_calibration(
        CATALOG.get('robotiq_2f85', 'parallel_gripper'), CONFIG / 'robotiq_2f85_aperture.yaml'
    )
    command = adapter.command(opening)
    sim = _settle('robotiq_2f85', command.joint, command.position)
    observation = adapter.observe(_sample(sim, (command.joint,)), now=float(sim.data.time))
    estimate = observation['aperture']
    assert estimate.status is ReadingStatus.ESTIMATED
    true_gap = pad_gap(sim.model, sim.data)
    # The servo stops ~0.003 rad short (spring links): ~0.03 mm of opening.
    assert true_gap == pytest.approx(opening, abs=3e-4)
    assert estimate.value == pytest.approx(true_gap, abs=1e-4)
    sim.close()

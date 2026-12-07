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
The force-actuated gripper models (actuation force_pid) for configurable speed.

- Each force model differs from the vendored Menagerie file only in meshdir
  and the actuator, and the existing servo model is left as it is.
- The actuator is a unit-gain tendon force with the upstream velocity
  damping and force range, so the PID output is the actuator force.
- With the configured PID gains, the model follows reference ramps of
  different speeds and holds the target (headless replica of the loop).
- The xacro passes the PID file to mujoco_ros2_control only when given.
"""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

from grasping_simulation import scenes
from grasping_simulation.force_control import load_gains, RampController
import mujoco
import pytest
import xacro

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MJCF = PACKAGE_ROOT / 'mjcf'
CONFIG = PACKAGE_ROOT / 'config'
MENAGERIE = MJCF / 'third_party' / 'menagerie'
UPSTREAM = {
    'franka_hand': MENAGERIE / 'franka_emika_panda' / 'hand.xml',
    'robotiq_2f85': MENAGERIE / 'robotiq_2f85' / '2f85.xml',
}
FORCE_MODEL = {
    'franka_hand': MJCF / 'franka_hand' / 'hand_force_ros2_control.xml',
    'robotiq_2f85': MJCF / 'robotiq_2f85' / '2f85_force_ros2_control.xml',
}
SERVO_MODEL = {
    'franka_hand': MJCF / 'franka_hand' / 'hand_ros2_control.xml',
    'robotiq_2f85': MJCF / 'robotiq_2f85' / '2f85_ros2_control.xml',
}
# Actuator velocity damping (biasprm[2]) and force range. Franka: the
# upstream values. Robotiq: the upstream force range; the damping is reduced
# from -10 so that low effort limits can still move the fingers (see the
# model's header comment).
DAMPING = {'franka_hand': -10.0, 'robotiq_2f85': -2.0}
FORCERANGE = {'franka_hand': (-100.0, 100.0), 'robotiq_2f85': (-5.0, 5.0)}
# (open, closed) in joint units; the Robotiq pads meet at about 0.78 rad.
STROKE = {'franka_hand': (0.04, 0.0), 'robotiq_2f85': (0.0, 0.75)}
TOLERANCE = {'franka_hand': 0.002, 'robotiq_2f85': 0.01}  # gateway goal tolerance
# Three speeds within each gripper's configured range (config/grippers.yaml).
SPEEDS = {'franka_hand': (0.01, 0.05, 0.1), 'robotiq_2f85': (0.2, 1.0, 1.5)}


def _without_actuator(path: Path) -> str:
    text = path.read_text(encoding='utf-8')
    text = re.sub(r'<!--.*?-->', '', text, flags=re.DOTALL)
    text = re.sub(r'<actuator>.*?</actuator>', '', text, flags=re.DOTALL)
    text = re.sub(r'meshdir="[^"]*"', '', text)
    return ''.join(text.split())


@pytest.mark.parametrize('gripper', sorted(FORCE_MODEL))
def test_force_model_changes_only_meshdir_and_actuator(gripper: str) -> None:
    assert _without_actuator(FORCE_MODEL[gripper]) == _without_actuator(UPSTREAM[gripper])
    # The servo model stays as it is.
    assert _without_actuator(SERVO_MODEL[gripper]) == _without_actuator(UPSTREAM[gripper])
    assert '<position ' in SERVO_MODEL[gripper].read_text(encoding='utf-8')


@pytest.mark.parametrize('gripper', sorted(FORCE_MODEL))
def test_actuator_is_a_damped_tendon_force(gripper: str) -> None:
    scene = MJCF / scenes.gripper_scene_file(gripper, 'force_pid')
    model = mujoco.MjModel.from_xml_path(str(scene))
    actuator = model.actuator(scenes.GRIPPERS[gripper].actuator)
    assert actuator.trntype[0] == mujoco.mjtTrn.mjTRN_TENDON
    assert actuator.gaintype[0] == mujoco.mjtGain.mjGAIN_FIXED
    assert actuator.gainprm[0] == 1.0
    assert actuator.biastype[0] == mujoco.mjtBias.mjBIAS_AFFINE
    assert list(actuator.biasprm[:3]) == [0.0, 0.0, DAMPING[gripper]]
    assert tuple(actuator.forcerange) == FORCERANGE[gripper]


@pytest.mark.parametrize(
    ('gripper', 'speed'),
    [(gripper, speed) for gripper in sorted(SPEEDS) for speed in SPEEDS[gripper]],
)
def test_follows_ramps_and_holds_the_target(gripper: str, speed: float, tmp_path: Path) -> None:
    opened, closed = STROKE[gripper]
    joint = scenes.GRIPPERS[gripper].actuator
    gains = load_gains(CONFIG / gripper / 'pids.yaml', joint)
    with scenes.headless_scene(gripper, None, tmp_path, MJCF, 'force_pid') as sim:
        controller = RampController(sim, joint, gains)
        controller.move(opened, 1.0, 0.5)  # settle open
        ramp = abs(closed - opened) / speed
        samples = controller.move(closed, speed, ramp + 1.0)
        # Tracking during the ramp: the lag stays below 10 % of the stroke.
        during = [abs(ref - pos) for t, ref, pos in samples if t - samples[0][0] < ramp]
        assert max(during) < 0.1 * abs(opened - closed)
        # Reached and held within the tolerance after the ramp.
        after = [pos for t, _, pos in samples if t - samples[0][0] > ramp + 0.5]
        assert all(abs(pos - closed) < TOLERANCE[gripper] for pos in after)


@pytest.mark.parametrize('gripper', sorted(SPEEDS))
def test_slower_ramps_take_longer(gripper: str, tmp_path: Path) -> None:
    opened, closed = STROKE[gripper]
    joint = scenes.GRIPPERS[gripper].actuator
    gains = load_gains(CONFIG / gripper / 'pids.yaml', joint)
    durations = []
    for speed in SPEEDS[gripper]:
        with scenes.headless_scene(gripper, None, tmp_path, MJCF, 'force_pid') as sim:
            controller = RampController(sim, joint, gains)
            controller.move(opened, 1.0, 0.5)
            samples = controller.move(closed, speed, abs(closed - opened) / speed + 1.0)
            start = samples[0][0]
            ninety = opened + 0.9 * (closed - opened)
            reached = next(t for t, _, pos in samples if (pos - ninety) * (closed - opened) >= 0)
            durations.append(reached - start)
            # Within 0.1 s of the ideal 90 % time.
            assert reached - start == pytest.approx(0.9 * abs(opened - closed) / speed, abs=0.1)
    assert durations[0] > durations[1] > durations[2]


@pytest.mark.parametrize('gripper', sorted(FORCE_MODEL))
def test_xacro_passes_the_pid_file_only_when_given(gripper: str) -> None:
    urdf = PACKAGE_ROOT / 'urdf' / f'{gripper}.urdf.xacro'

    def hardware_params(mappings: dict[str, str]) -> dict[str, str]:
        root = ET.fromstring(xacro.process_file(str(urdf), mappings=mappings).toxml())
        return {
            param.get('name', ''): (param.text or '').strip()
            for param in root.iter('param')
            if param.get('name') in ('pids_config_file', 'mujoco_model')
        }

    assert 'pids_config_file' not in hardware_params({})
    assert hardware_params({'pids_config_file': '/x/pids.yaml'})['pids_config_file'] == (
        '/x/pids.yaml'
    )


def test_unknown_actuation_or_missing_variant() -> None:
    with pytest.raises(ValueError, match='actuation'):
        scenes.gripper_scene_file('franka_hand', 'hydraulic')

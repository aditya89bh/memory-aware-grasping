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
The ROS 2 description of the simulated Franka hand matches its MuJoCo model.

- The derived MJCF differs from the vendored Menagerie file only in meshdir
  and the actuator, and the new actuator produces the same motion.
- The URDF kinematics (used for TF) reproduce MuJoCo body poses.
- The ros2_control block exports the documented interfaces.
"""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

from grasping_simulation.urdf_kinematics import link_poses
import mujoco
import numpy as np
import pytest
import xacro

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MJCF = PACKAGE_ROOT / 'mjcf'
UPSTREAM_HAND = MJCF / 'third_party' / 'menagerie' / 'franka_emika_panda' / 'hand.xml'
DERIVED_HAND = MJCF / 'franka_hand' / 'hand_ros2_control.xml'
UPSTREAM_SCENE = MJCF / 'franka_hand' / 'scene.xml'
ROS_SCENE = MJCF / 'franka_hand' / 'ros2_control_scene.xml'
URDF = PACKAGE_ROOT / 'urdf' / 'franka_hand.urdf.xacro'
CTRL_PER_METRE = 255.0 / 0.04  # upstream actuator scaling


def _without_actuator(path: Path) -> str:
    text = path.read_text(encoding='utf-8')
    text = re.sub(r'<!--.*?-->', '', text, flags=re.DOTALL)
    text = re.sub(r'<actuator>.*?</actuator>', '', text, flags=re.DOTALL)
    text = re.sub(r'meshdir="[^"]*"', '', text)
    return ''.join(text.split())


def test_derived_mjcf_changes_only_meshdir_and_actuator() -> None:
    assert _without_actuator(DERIVED_HAND) == _without_actuator(UPSTREAM_HAND)


def test_derived_actuator_reproduces_upstream_motion() -> None:
    upstream = mujoco.MjModel.from_xml_path(str(UPSTREAM_SCENE))
    derived = mujoco.MjModel.from_xml_path(str(ROS_SCENE))
    assert derived.actuator(0).name == 'finger_joint1'
    np.testing.assert_allclose(derived.actuator(0).ctrlrange, [0.0, 0.04])
    for target in (0.0, 0.013, 0.04):
        trajectories = []
        for model, ctrl in ((upstream, target * CTRL_PER_METRE), (derived, target)):
            data = mujoco.MjData(model)
            data.qpos[:] = 0.02
            data.ctrl[0] = ctrl
            positions = []
            for _ in range(500):
                mujoco.mj_step(model, data)
                positions.append(data.qpos.copy())
            trajectories.append(np.array(positions))
        np.testing.assert_allclose(trajectories[0], trajectories[1], rtol=0, atol=1e-12)


def _urdf() -> ET.Element:
    return ET.fromstring(xacro.process_file(str(URDF)).toxml())


@pytest.mark.parametrize('q', [0.0, 0.02, 0.04])
def test_urdf_kinematics_match_mujoco(q: float) -> None:
    model = mujoco.MjModel.from_xml_path(str(ROS_SCENE))
    data = mujoco.MjData(model)
    data.qpos[:] = q
    mujoco.mj_kinematics(model, data)
    urdf = link_poses(_urdf(), {'finger_joint1': q})
    for body in ('hand', 'left_finger', 'right_finger'):
        position, rotation = urdf[body]
        np.testing.assert_allclose(position, data.body(body).xpos, atol=1e-9)
        np.testing.assert_allclose(rotation, data.body(body).xmat.reshape(3, 3), atol=1e-9)


def test_ros2_control_interfaces() -> None:
    joints = {
        joint.get('name'): joint
        for joint in _urdf().iter('ros2_control')
        for joint in joint.findall('joint')
    }
    assert set(joints) == {'finger_joint1', 'finger_joint2'}

    def names(joint: ET.Element, kind: str) -> list[str | None]:
        return [element.get('name') for element in joint.findall(kind)]

    assert names(joints['finger_joint1'], 'command_interface') == ['position']
    assert names(joints['finger_joint1'], 'state_interface') == ['position', 'velocity']
    assert names(joints['finger_joint2'], 'command_interface') == []
    assert names(joints['finger_joint2'], 'state_interface') == ['position']
    mimic = joints['finger_joint2'].find("param[@name='mimic']")
    assert mimic is not None and mimic.text == 'finger_joint1'
    # No effort interface: the simulated effort is not a measured quantity.
    assert 'effort' not in names(joints['finger_joint1'], 'state_interface')

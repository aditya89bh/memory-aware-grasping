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

import mujoco
import numpy as np
from numpy.typing import NDArray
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


def _rotation(rpy: NDArray[np.float64]) -> NDArray[np.float64]:
    roll, pitch, yaw = rpy
    rx = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    ry = np.array(
        [[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]]
    )
    rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    rotation: NDArray[np.float64] = rz @ ry @ rx
    return rotation


def _vector(element: ET.Element | None, attribute: str) -> NDArray[np.float64]:
    if element is None:
        return np.zeros(3)
    return np.array([float(v) for v in element.get(attribute, '0 0 0').split()])


def _urdf_link_poses(q: float) -> dict[str, tuple[NDArray[np.float64], NDArray[np.float64]]]:
    """World poses of the URDF links with both fingers at ``q``."""
    poses = {'world': (np.zeros(3), np.eye(3))}
    joints = _urdf().findall('joint')
    while len(poses) < len(joints) + 1:
        for joint in joints:
            parent = joint.find('parent')
            child = joint.find('child')
            assert parent is not None and child is not None
            if parent.get('link') not in poses or child.get('link') in poses:
                continue
            origin = joint.find('origin')
            xyz = (
                np.array([float(v) for v in origin.get('xyz', '0 0 0').split()])
                if origin is not None
                else np.zeros(3)
            )
            rpy = (
                np.array([float(v) for v in origin.get('rpy', '0 0 0').split()])
                if origin is not None
                else np.zeros(3)
            )
            position, rotation = poses[str(parent.get('link'))]
            child_rotation = rotation @ _rotation(rpy)
            child_position = position + rotation @ xyz
            if joint.get('type') == 'prismatic':
                axis_element = joint.find('axis')
                assert axis_element is not None
                axis = np.array([float(v) for v in str(axis_element.get('xyz')).split()])
                child_position = child_position + child_rotation @ axis * q
            poses[str(child.get('link'))] = (child_position, child_rotation)
    return poses


@pytest.mark.parametrize('q', [0.0, 0.02, 0.04])
def test_urdf_kinematics_match_mujoco(q: float) -> None:
    model = mujoco.MjModel.from_xml_path(str(ROS_SCENE))
    data = mujoco.MjData(model)
    data.qpos[:] = q
    mujoco.mj_kinematics(model, data)
    urdf = _urdf_link_poses(q)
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

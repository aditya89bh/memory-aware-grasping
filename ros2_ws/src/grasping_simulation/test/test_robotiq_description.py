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
The ROS 2 description of the simulated Robotiq 2F-85 matches its MuJoCo model.

- The derived MJCF differs from the vendored Menagerie file only in meshdir
  and the actuator, and the new actuator produces the same motion.
- The URDF kinematics (open tree with mimic joints) reproduce MuJoCo body
  poses in free motion.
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
UPSTREAM = MJCF / 'third_party' / 'menagerie' / 'robotiq_2f85' / '2f85.xml'
DERIVED = MJCF / 'robotiq_2f85' / '2f85_ros2_control.xml'
UPSTREAM_SCENE = MJCF / 'robotiq_2f85' / 'scene.xml'
ROS_SCENE = MJCF / 'robotiq_2f85' / 'ros2_control_scene.xml'
URDF = PACKAGE_ROOT / 'urdf' / 'robotiq_2f85.urdf.xacro'
CTRL_PER_RAD = 255.0 / 0.8  # upstream actuator scaling
BODIES = ['base_mount', 'base'] + [
    f'{side}_{part}'
    for side in ('left', 'right')
    for part in ('driver', 'coupler', 'spring_link', 'follower', 'pad')
]


def _without_actuator(path: Path) -> str:
    text = path.read_text(encoding='utf-8')
    text = re.sub(r'<!--.*?-->', '', text, flags=re.DOTALL)
    text = re.sub(r'<actuator>.*?</actuator>', '', text, flags=re.DOTALL)
    text = re.sub(r'meshdir="[^"]*"', '', text)
    return ''.join(text.split())


def _urdf() -> ET.Element:
    return ET.fromstring(xacro.process_file(str(URDF)).toxml())


def test_derived_mjcf_changes_only_meshdir_and_actuator() -> None:
    assert _without_actuator(DERIVED) == _without_actuator(UPSTREAM)


def test_derived_actuator_reproduces_upstream_motion() -> None:
    upstream = mujoco.MjModel.from_xml_path(str(UPSTREAM_SCENE))
    derived = mujoco.MjModel.from_xml_path(str(ROS_SCENE))
    assert derived.actuator(0).name == 'left_driver_joint'
    np.testing.assert_allclose(derived.actuator(0).ctrlrange, [0.0, 0.8])
    # Upstream rounds its gain (0.3137255 vs 100 * 0.8 / 255): targets differ
    # by at most 3e-8 rad. In free motion the trajectories agree to 1e-6 rad;
    # at full close the pads touch and contact amplifies the difference.
    for target, tolerance in ((0.0, 1e-6), (0.3, 1e-6), (0.6, 1e-6), (0.8, 2e-4)):
        trajectories = []
        for model, ctrl in ((upstream, target * CTRL_PER_RAD), (derived, target)):
            data = mujoco.MjData(model)
            data.ctrl[0] = ctrl
            positions = []
            for _ in range(500):
                mujoco.mj_step(model, data)
                positions.append(data.qpos.copy())
            trajectories.append(np.array(positions))
        np.testing.assert_allclose(
            trajectories[0], trajectories[1], rtol=0, atol=tolerance, err_msg=str(target)
        )


@pytest.mark.parametrize('target', [0.0, 0.2, 0.4, 0.6, 0.75])
def test_urdf_kinematics_match_mujoco_in_free_motion(target: float) -> None:
    model = mujoco.MjModel.from_xml_path(str(ROS_SCENE))
    data = mujoco.MjData(model)
    data.ctrl[0] = target
    for _ in range(1000):
        mujoco.mj_step(model, data)
    driver = float(data.joint('left_driver_joint').qpos[0])
    poses = link_poses(_urdf(), {'left_driver_joint': driver})
    for body in BODIES:
        position, rotation = poses[body]
        # Mimic joints use the linear free-motion relation (residual < 1e-3 rad).
        np.testing.assert_allclose(position, data.body(body).xpos, atol=2e-4, err_msg=body)
        np.testing.assert_allclose(
            rotation, data.body(body).xmat.reshape(3, 3), atol=2e-3, err_msg=body
        )


def test_ros2_control_interfaces() -> None:
    joints = [
        joint for system in _urdf().iter('ros2_control') for joint in system.findall('joint')
    ]
    assert [joint.get('name') for joint in joints] == ['left_driver_joint']
    joint = joints[0]
    assert [e.get('name') for e in joint.findall('command_interface')] == ['position']
    assert [e.get('name') for e in joint.findall('state_interface')] == ['position', 'velocity']


def test_every_other_joint_mimics_the_driver() -> None:
    for joint in _urdf().findall('joint'):
        if joint.get('type') == 'fixed' or joint.get('name') == 'left_driver_joint':
            continue
        mimic = joint.find('mimic')
        assert mimic is not None, joint.get('name')
        assert mimic.get('joint') == 'left_driver_joint'

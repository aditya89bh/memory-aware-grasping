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
Forward kinematics of a URDF, for comparing descriptions with MJCF models.

Supports fixed, revolute, continuous and prismatic joints and URDF mimic
joints. Only what the simulation tests need; not a general URDF library.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import numpy as np
from numpy.typing import NDArray

Pose = tuple[NDArray[np.float64], NDArray[np.float64]]  # (position, rotation matrix)


def _vector(
    element: ET.Element | None, attribute: str, default: str = '0 0 0'
) -> NDArray[np.float64]:
    text = default if element is None else element.get(attribute, default)
    return np.array([float(v) for v in text.split()])


def rpy_to_matrix(rpy: NDArray[np.float64]) -> NDArray[np.float64]:
    """Rotation matrix for URDF roll-pitch-yaw (fixed axes x, y, z)."""
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll),
        np.sin(roll),
        np.cos(pitch),
        np.sin(pitch),
        np.cos(yaw),
        np.sin(yaw),
    )
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    rotation: NDArray[np.float64] = rz @ ry @ rx
    return rotation


def axis_angle_to_matrix(axis: NDArray[np.float64], angle: float) -> NDArray[np.float64]:
    """Rotation matrix for ``angle`` (rad) about the unit vector ``axis``."""
    x, y, z = axis / np.linalg.norm(axis)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    rotation: NDArray[np.float64] = (
        np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew @ skew
    )
    return rotation


def joint_values(urdf: ET.Element, positions: dict[str, float]) -> dict[str, float]:
    """Expand ``positions`` with the values of mimic joints."""
    values = dict(positions)
    for joint in urdf.findall('joint'):
        mimic = joint.find('mimic')
        if mimic is not None:
            source = values[str(mimic.get('joint'))]
            multiplier = float(mimic.get('multiplier', '1'))
            offset = float(mimic.get('offset', '0'))
            values[str(joint.get('name'))] = multiplier * source + offset
    return values


def link_poses(urdf: ET.Element, positions: dict[str, float]) -> dict[str, Pose]:
    """
    Return the pose of every link in the frame of the root link.

    ``positions`` gives the value of each non-fixed, non-mimic joint.
    """
    values = joint_values(urdf, positions)
    joints = urdf.findall('joint')
    children = {str(_child(joint)) for joint in joints}
    roots = [
        str(link.get('name')) for link in urdf.findall('link') if link.get('name') not in children
    ]
    if len(roots) != 1:
        raise ValueError(f'expected one root link, found {roots}')
    poses: dict[str, Pose] = {roots[0]: (np.zeros(3), np.eye(3))}
    pending = list(joints)
    while pending:
        progressed = False
        for joint in list(pending):
            parent_element = joint.find('parent')
            assert parent_element is not None
            parent = str(parent_element.get('link'))
            if parent not in poses:
                continue
            origin = joint.find('origin')
            position, rotation = poses[parent]
            child_position = position + rotation @ _vector(origin, 'xyz')
            child_rotation = rotation @ rpy_to_matrix(_vector(origin, 'rpy'))
            kind = joint.get('type')
            if kind != 'fixed':
                axis = _vector(joint.find('axis'), 'xyz', '1 0 0')
                value = values[str(joint.get('name'))]
                if kind == 'prismatic':
                    child_position = child_position + child_rotation @ axis * value
                else:
                    child_rotation = child_rotation @ axis_angle_to_matrix(axis, value)
            poses[str(_child(joint))] = (child_position, child_rotation)
            pending.remove(joint)
            progressed = True
        if not progressed:
            raise ValueError('joints not connected to the root link')
    return poses


def _child(joint: ET.Element) -> str | None:
    child = joint.find('child')
    return None if child is None else child.get('link')

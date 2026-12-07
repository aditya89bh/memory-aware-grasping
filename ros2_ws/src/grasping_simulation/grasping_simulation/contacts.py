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
Contact ground truth between a grasp object and a gripper (simulator only).

These quantities are not observable on the real grippers. They are for tests
and the evaluator, never for controllers.
"""

from __future__ import annotations

import mujoco
import numpy as np


def subtree_bodies(model: mujoco.MjModel, root: str) -> set[int]:
    """Return the ids of body ``root`` and all its descendants."""
    root_id = model.body(root).id
    bodies = set()
    for body in range(model.nbody):
        ancestor = body
        while ancestor not in (0, root_id):
            ancestor = int(model.body_parentid[ancestor])
        if ancestor == root_id:
            bodies.add(body)
    return bodies


def object_contact_forces(
    model: mujoco.MjModel, data: mujoco.MjData, object_body: str, gripper_root: str
) -> dict[str, float]:
    """
    Return the total contact normal force (N) on ``object_body`` per gripper body.

    Only bodies in the subtree of ``gripper_root`` that touch the object are
    listed.
    """
    gripper = subtree_bodies(model, gripper_root)
    object_id = model.body(object_body).id
    wrench = np.zeros(6)
    forces: dict[str, float] = {}
    for index in range(data.ncon):
        contact = data.contact[index]
        bodies = {int(model.geom_bodyid[contact.geom1]), int(model.geom_bodyid[contact.geom2])}
        if object_id not in bodies:
            continue
        others = (bodies - {object_id}) & gripper
        if not others:
            continue
        mujoco.mj_contactForce(model, data, index, wrench)
        name = model.body(others.pop()).name
        forces[name] = forces.get(name, 0.0) + float(wrench[0])
    return forces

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
Adapter for the simulated Franka hand.

Native interface (gateway): ``finger_joint1``, the opening of one finger in
m, a finger speed limit in m/s and an actuator (tendon) force limit in N.
``finger_joint2`` mirrors the first finger and is measured, not commanded.
"""

from __future__ import annotations

from grasping_control.adapters.common import GripperAdapter

# The measured joints in /joint_states.
FINGER_JOINTS = ('finger_joint1', 'finger_joint2')


class FrankaHandAdapter(GripperAdapter):
    """Translation between application quantities and the Franka hand."""

    GRIPPER_ID = 'franka_hand'

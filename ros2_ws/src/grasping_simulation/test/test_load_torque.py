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


"""A load may carry a torque (05C targeted validation); scenario loads carry none."""

from __future__ import annotations

from grasping_simulation import experimental_scenarios
from grasping_simulation.ros_evaluation import _rotate_into_body, _wrench, SegmentedLoad
import numpy as np
import pytest


def test_a_scenario_load_has_no_torque() -> None:
    scenarios = experimental_scenarios.load_scenarios(experimental_scenarios.V2_FILE)
    assert all(load.torque_nm == (0.0, 0.0, 0.0) for load in scenarios.loads)
    wrench = _wrench(np.array([0.0, 0.0, -5.0]), 0.05)
    torque = wrench.wrench.wrench.torque
    assert (torque.x, torque.y, torque.z) == (0.0, 0.0, 0.0)


def test_a_torque_is_sent_in_the_object_frame_like_the_force() -> None:
    quarter_turn = np.array([np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)])  # 90 degrees about z
    body = _rotate_into_body(np.array([0.5, 0.0, 0.0]), quarter_turn)
    assert body == pytest.approx([0.0, -0.5, 0.0])
    wrench = _wrench(np.array([0.0, 0.0, -5.0]), 0.05, body)
    torque = wrench.wrench.wrench.torque
    assert (torque.x, torque.y, torque.z) == pytest.approx((0.0, -0.5, 0.0))


def test_a_segmented_load_without_torque_sends_none() -> None:
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    assert SegmentedLoad((0.0, 0.0, -5.0), identity, 1.0)._body_torque is None
    twisted = SegmentedLoad((0.0, 0.0, -5.0), identity, 1.0, torque_nm=(0.0, 0.5, 0.0))
    assert twisted._body_torque == pytest.approx([0.0, 0.5, 0.0])

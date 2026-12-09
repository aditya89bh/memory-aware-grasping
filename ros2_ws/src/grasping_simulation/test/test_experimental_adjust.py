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

"""Bounds of the experimental effort adjustment (no ROS graph needed)."""

import math

from grasping_simulation.experimental_adjust import check_bounds, clamp_parameters


def test_an_effort_within_the_range_is_accepted() -> None:
    assert check_bounds(10.0, 2.0, 100.0, 20.0, None) == ''
    assert check_bounds(2.0, 2.0, 100.0, None, 5.0) == ''  # no previous limit: no step check


def test_an_effort_outside_the_range_is_refused_not_clipped() -> None:
    assert 'outside' in check_bounds(1.0, 2.0, 100.0, 20.0, None)
    assert 'outside' in check_bounds(120.0, 2.0, 100.0, 20.0, None)
    assert 'outside' in check_bounds(math.nan, 2.0, 100.0, 20.0, None)
    assert 'outside' in check_bounds(-5.0, 0.5, 5.0, None, None)


def test_a_step_larger_than_the_bound_is_refused() -> None:
    assert 'exceeds the step' in check_bounds(40.0, 2.0, 100.0, 20.0, 10.0)
    assert check_bounds(30.0, 2.0, 100.0, 20.0, 10.0) == ''


def test_the_parameters_are_the_pid_output_clamp() -> None:
    parameters = clamp_parameters('finger_joint1', 12.5)
    values = {p.name: p.value.double_value for p in parameters}
    assert values == {
        'pid_gains.position.finger_joint1.u_clamp_max': 12.5,
        'pid_gains.position.finger_joint1.u_clamp_min': -12.5,
    }

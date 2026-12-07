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

"""The PID output clamp parameters with which the gateway applies an effort."""

from grasping_control.gateway import effort_parameters
from rcl_interfaces.msg import ParameterType


def test_effort_sets_a_symmetric_double_clamp() -> None:
    parameters = effort_parameters('finger_joint1', 35.5)
    assert [(p.name, p.value.type, p.value.double_value) for p in parameters] == [
        ('pid_gains.position.finger_joint1.u_clamp_max', ParameterType.PARAMETER_DOUBLE, 35.5),
        ('pid_gains.position.finger_joint1.u_clamp_min', ParameterType.PARAMETER_DOUBLE, -35.5),
    ]

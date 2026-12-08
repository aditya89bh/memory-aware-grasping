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
"""The Robotiq 2F-85 adapter (translation only; no ROS 2 graph)."""

import math
from pathlib import Path

from grasping_control.adapters.common import (
    AdapterError,
    JointSample,
    NativeCommand,
    ReadingStatus,
)
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_control.units import UnitError
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
NAN = math.nan


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


@pytest.fixture
def adapter(catalog: CapabilityCatalog) -> RobotiqAdapter:
    return RobotiqAdapter(catalog.get('robotiq_2f85', 'trajectory'))


def test_the_adapter_is_bound_to_a_robotiq_profile(catalog: CapabilityCatalog) -> None:
    adapter = RobotiqAdapter.from_catalog(catalog, 'parallel_gripper')
    assert adapter.joint == 'left_driver_joint'
    assert adapter.backend == 'parallel_gripper'
    with pytest.raises(AdapterError, match='needs a robotiq_2f85 profile'):
        RobotiqAdapter(catalog.get('franka_hand', 'trajectory'))


def test_native_commands_are_not_converted(adapter: RobotiqAdapter) -> None:
    command = adapter.native(0.4, 1.0, 5.0)
    assert command == NativeCommand('left_driver_joint', 0.4, 1.0, 5.0)
    assert adapter.native(0.4) == NativeCommand('left_driver_joint', 0.4)
    with pytest.raises(UnitError):
        adapter.native(NAN)


def test_the_driver_angle_is_measured(adapter: RobotiqAdapter) -> None:
    sample = JointSample(5.0, ('left_driver_joint',), (0.3,), (NAN,), (NAN,))
    observation = adapter.observe(sample, now=5.1)
    assert observation['position'].status is ReadingStatus.MEASURED
    assert observation['position'].value == pytest.approx(0.3)
    assert observation['position'].unit == 'rad'
    # Without a calibration there is no aperture estimate, not a zero.
    assert observation['aperture'].status is ReadingStatus.UNAVAILABLE
    assert observation['aperture'].value is None
    for quantity in ('speed', 'effort', 'grasp_force', 'motor_current', 'object_detected'):
        assert observation[quantity].status is ReadingStatus.UNAVAILABLE, quantity
        assert observation[quantity].value is None, quantity

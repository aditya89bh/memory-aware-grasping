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
"""The Franka hand adapter (translation only; no ROS 2 graph)."""

from pathlib import Path

from grasping_control.adapters.common import AdapterError, NativeCommand
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.gateway_client import goal_for
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


def test_the_adapter_is_bound_to_a_franka_profile(catalog: CapabilityCatalog) -> None:
    adapter = FrankaHandAdapter.from_catalog(catalog, 'trajectory')
    assert adapter.joint == 'finger_joint1'
    assert adapter.backend == 'trajectory'
    assert adapter.capabilities is catalog.get('franka_hand', 'trajectory')
    with pytest.raises(AdapterError, match='needs a franka_hand profile'):
        FrankaHandAdapter(catalog.get('robotiq_2f85', 'trajectory'))


def test_native_commands_become_gateway_goals() -> None:
    goal = goal_for(NativeCommand('finger_joint1', 0.02, 0.05, 20.0))
    assert list(goal.command.name) == ['finger_joint1']
    assert list(goal.command.position) == [0.02]
    assert list(goal.command.velocity) == [0.05]
    assert list(goal.command.effort) == [20.0]
    # Omitted inputs are omitted, not zero: the gateway applies its defaults.
    bare = goal_for(NativeCommand('finger_joint1', 0.02))
    assert list(bare.command.velocity) == []
    assert list(bare.command.effort) == []

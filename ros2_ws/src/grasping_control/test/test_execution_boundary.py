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
Only the gateway names low-level controller and simulator paths (static).

The running graph is checked in test_execution_boundary_ros.py.
"""

from pathlib import Path

from grasping_control import boundary, gateway

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
APPLICATION_FILES = sorted(
    [
        *(PACKAGE_ROOT / 'grasping_control').rglob('*.py'),
        *(PACKAGE_ROOT / 'launch').rglob('*.py'),
        *(PACKAGE_ROOT / 'scripts').iterdir(),
        *(PACKAGE_ROOT / 'config').iterdir(),
    ]
)
# The gateway executes goals through the low-level paths; boundary declares
# them.
ALLOWED = {PACKAGE_ROOT / 'grasping_control' / name for name in ('gateway.py', 'boundary.py')}


def test_supported_and_low_level_paths_are_disjoint() -> None:
    assert not [name for name in boundary.SUPPORTED_INTERFACES if boundary.is_low_level(name)]
    assert gateway.COMMAND_ACTION in boundary.SUPPORTED_INTERFACES
    assert gateway.READY_SERVICE in boundary.SUPPORTED_INTERFACES


def test_gateway_backends_are_declared_low_level() -> None:
    for action in gateway.BACKENDS.values():
        assert action in boundary.LOW_LEVEL_INTERFACES
    assert f'{gateway.EFFORT_PARAMETERS_NODE}/set_parameters' in boundary.LOW_LEVEL_INTERFACES


def test_is_low_level_matches_sub_names() -> None:
    assert boundary.is_low_level('/gripper_controller/follow_joint_trajectory/_action/send_goal')
    assert not boundary.is_low_level('/gripper_controller/follow_joint_trajectoryx')
    assert not boundary.is_low_level('/gripper/command/_action/send_goal')


def test_only_the_gateway_names_low_level_paths() -> None:
    for path in APPLICATION_FILES:
        if path in ALLOWED:
            continue
        text = path.read_text(encoding='utf-8')
        named = [name for name in boundary.LOW_LEVEL_INTERFACES if name in text]
        assert not named, (path, named)

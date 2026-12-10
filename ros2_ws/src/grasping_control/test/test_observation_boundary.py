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
grasping_control stays on the policy side of the observation boundary.

The package (the gripper command gateway, its launch file and helpers) must
not name an evaluator topic or import the simulator's ground-truth tooling
(grasping_simulation.observations documents the boundary). Its tests may
read evaluator data, as evaluators. The running graph is checked in
test_observation_boundary_ros.py.
"""

import ast
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
APPLICATION_FILES = sorted(
    [
        *(PACKAGE_ROOT / 'grasping_control').rglob('*.py'),
        *(PACKAGE_ROOT / 'launch').rglob('*.py'),
        *(PACKAGE_ROOT / 'scripts').iterdir(),
        *(PACKAGE_ROOT / 'config').iterdir(),
    ]
)
# Test helpers used by tests only.
TEST_HELPERS = {PACKAGE_ROOT / 'grasping_control' / 'ros_testing.py'}
# grasping_simulation modules that read simulator ground truth or act on the
# simulation outside the gateway (experimental_stop, experimental_adjust).
GROUND_TRUTH_MODULES = {
    'grasping_simulation.contacts',
    'grasping_simulation.headless',
    'grasping_simulation.force_control',
    'grasping_simulation.parameter_response',
    'grasping_simulation.demo',
    'grasping_simulation.aperture_calibration',
    'grasping_simulation.evaluation',
    'grasping_simulation.conventional_tuning',
    'grasping_simulation.ros_evaluation',
    'grasping_simulation.experimental_stop',
    'grasping_simulation.experimental_adjust',
    'grasping_simulation.instrumented',
    'mujoco',
}


def test_application_files_are_found() -> None:
    names = {path.name for path in APPLICATION_FILES}
    assert {'gateway.py', 'gripper_control.launch.py', 'grippers.yaml'} <= names
    # Subpackages are scanned too.
    assert {'franka.py', 'gateway_client.py', 'capabilities.yaml'} <= names


def test_no_evaluator_topic_is_named() -> None:
    for path in APPLICATION_FILES:
        assert '/evaluator' not in path.read_text(encoding='utf-8'), path


def _imports(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding='utf-8'))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
            names.update(f'{node.module}.{alias.name}' for alias in node.names)
    return names


EXPERIMENTAL_PACKAGE = PACKAGE_ROOT / 'grasping_control' / 'experimental'


def test_production_code_does_not_use_the_experimental_prototypes() -> None:
    # The experimental sensing prototypes (assignment 04A) are not inputs of
    # the application, the session, the classifier or the gateway.
    for path in APPLICATION_FILES:
        if path.suffix != '.py' or EXPERIMENTAL_PACKAGE in path.parents:
            continue
        imported = _imports(path)
        assert not any(name.startswith('grasping_control.experimental') for name in imported), path


def test_no_ground_truth_tooling_is_imported() -> None:
    for path in APPLICATION_FILES:
        if path.suffix != '.py' and path.parent.name != 'scripts':
            continue
        if path in TEST_HELPERS:
            continue
        assert not _imports(path) & GROUND_TRUTH_MODULES, path


SENSING_PACKAGE = PACKAGE_ROOT / 'grasping_control' / 'sensing'
SENSING_IMPORTS = (
    'grasping_control.adapters.common',
    'grasping_control.application.records',
    'grasping_control.sensing',
)


def test_production_sensing_uses_application_observations_only() -> None:
    # The production sensing package (04B) is promoted from the prototypes,
    # not built on them: it reads the adapter's readings and the issued
    # command only.
    files = sorted(SENSING_PACKAGE.glob('*.py'))
    assert files
    for path in files:
        for name in _imports(path):
            if name.startswith(('grasping_control', 'grasping_simulation')):
                assert name.startswith(SENSING_IMPORTS), (path, name)

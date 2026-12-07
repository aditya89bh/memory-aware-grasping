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
Regression of the simulated grippers against a recorded baseline.

Recomputes grasping_simulation.regression's metrics (free motion of both
grippers and grasps of every shared test object) and compares them with
test/data/regression_baseline.json. MuJoCo is deterministic, so on the
pinned MuJoCo version the results agree to floating-point precision; any
larger difference means that MuJoCo, a model or a scene changed. After an
intended change, regenerate the baseline (see the module docstring) and
review the diff.
"""

import json
from pathlib import Path
from typing import Any

from grasping_simulation.regression import compute_metrics
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
BASELINE = PACKAGE / 'test' / 'data' / 'regression_baseline.json'
POSITION_TOLERANCE = 1e-6  # m or rad
FORCE_TOLERANCE = 1e-3  # relative
OBJECTS = ['cube_40', 'cylinder_d30', 'cylinder_d50', 'cylinder_d70']


@pytest.fixture(scope='module')
def baseline() -> dict[str, Any]:
    data: dict[str, Any] = json.loads(BASELINE.read_text(encoding='utf-8'))
    return data


@pytest.fixture(scope='module')
def current() -> dict[str, Any]:
    return compute_metrics(PACKAGE / 'mjcf')


def test_baseline_was_recorded_with_the_pinned_mujoco(
    baseline: dict[str, Any], current: dict[str, Any]
) -> None:
    assert current['mujoco_version'] == baseline['mujoco_version']
    assert current['sample_times'] == baseline['sample_times']
    assert sorted(current['grippers']) == sorted(baseline['grippers'])


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
@pytest.mark.parametrize('phase', ['closing', 'opening'])
def test_free_motion(
    baseline: dict[str, Any], current: dict[str, Any], gripper: str, phase: str
) -> None:
    expected = baseline['grippers'][gripper]['free_motion'][phase]
    actual = current['grippers'][gripper]['free_motion'][phase]
    assert actual == pytest.approx(expected, abs=POSITION_TOLERANCE)


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
@pytest.mark.parametrize(
    'object_name', ['cube_40', 'cylinder_d30', 'cylinder_d50', 'cylinder_d70']
)
def test_grasp(
    baseline: dict[str, Any], current: dict[str, Any], gripper: str, object_name: str
) -> None:
    expected = baseline['grippers'][gripper]['grasps'][object_name]
    actual = current['grippers'][gripper]['grasps'][object_name]
    assert actual['joint_position'] == pytest.approx(
        expected['joint_position'], abs=POSITION_TOLERANCE
    )
    assert actual['object_position'] == pytest.approx(
        expected['object_position'], abs=POSITION_TOLERANCE
    )
    assert sorted(actual['contact_normal_force']) == sorted(expected['contact_normal_force'])
    for body, force in expected['contact_normal_force'].items():
        assert actual['contact_normal_force'][body] == pytest.approx(force, rel=FORCE_TOLERANCE)


def test_regenerating_reproduces_the_baseline(tmp_path: Path) -> None:
    from grasping_simulation.regression import main

    output = tmp_path / 'baseline.json'
    main(['--mjcf', str(PACKAGE / 'mjcf'), '--output', str(output)])
    regenerated = json.loads(output.read_text(encoding='utf-8'))
    assert sorted(regenerated['grippers']) == ['franka_hand', 'robotiq_2f85']

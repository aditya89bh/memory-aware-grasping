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
Regression of the force-actuated grippers against the v2 baseline.

Recomputes grasping_simulation.regression's force_pid cases (free closing
at three speeds, grasps of every shared object at the default speed and
effort, and one object at three effort limits) and compares them with
test/data/regression_baseline_v2_force_pid.json. The v1 baseline of the
position-servo models (test/data/regression_baseline.json,
test_regression.py) is kept unchanged and is checked separately.

MuJoCo and the replica of the PID loop are deterministic, so on the pinned
MuJoCo version the results agree to floating-point precision.
"""

import json
from pathlib import Path
from typing import Any

from grasping_simulation import regression
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
DATA = PACKAGE / 'test' / 'data'
BASELINE = DATA / 'regression_baseline_v2_force_pid.json'
POSITION_TOLERANCE = 1e-6  # m or rad
TIME_TOLERANCE = 0.011  # s: one control period
FORCE_TOLERANCE = 1e-3  # relative
FORCE_FLOOR = 1e-3  # N or N*m: absolute, for forces near zero
GRIPPERS = ['franka_hand', 'robotiq_2f85']
CASES = [(gripper, name) for gripper in GRIPPERS for name in regression.force_cases(gripper)]


@pytest.fixture(scope='module')
def baseline() -> dict[str, Any]:
    data: dict[str, Any] = json.loads(BASELINE.read_text(encoding='utf-8'))
    return data


@pytest.fixture(scope='module')
def current() -> dict[str, Any]:
    return regression.compute_force_metrics(PACKAGE / 'mjcf', PACKAGE / 'config')


def test_baselines_are_versioned_separately(baseline: dict[str, Any]) -> None:
    assert baseline['baseline_version'] == regression.FORCE_BASELINE_VERSION == 2
    assert baseline['actuation'] == 'force_pid'
    v1 = json.loads((DATA / 'regression_baseline.json').read_text(encoding='utf-8'))
    assert 'baseline_version' not in v1  # v1 is the P01 file, unchanged
    assert sorted(v1['grippers']['franka_hand']) == ['free_motion', 'grasps']


def test_recorded_with_the_pinned_mujoco_and_same_cases(
    baseline: dict[str, Any], current: dict[str, Any]
) -> None:
    assert current['mujoco_version'] == baseline['mujoco_version']
    for gripper in GRIPPERS:
        assert sorted(current['grippers'][gripper]) == sorted(baseline['grippers'][gripper])


@pytest.mark.parametrize(('gripper', 'case'), CASES)
def test_case(baseline: dict[str, Any], current: dict[str, Any], gripper: str, case: str) -> None:
    expected = baseline['grippers'][gripper][case]
    actual = current['grippers'][gripper][case]
    for key in ('object_name', 'target', 'speed', 'effort', 'reached'):
        assert actual[key] == expected[key], key
    for key in ('final_position', 'tracking_error'):
        assert actual[key] == pytest.approx(expected[key], abs=POSITION_TOLERANCE), key
    assert actual['object_displacement'] == pytest.approx(
        expected['object_displacement'], abs=POSITION_TOLERANCE
    )
    assert actual['motion_time'] == pytest.approx(expected['motion_time'], abs=TIME_TOLERANCE)
    if expected['first_contact_time'] is None:
        assert actual['first_contact_time'] is None
    else:
        assert actual['first_contact_time'] == pytest.approx(
            expected['first_contact_time'], abs=TIME_TOLERANCE
        )
    for key in ('actuator_force', 'contact_force'):
        assert actual[key] == pytest.approx(expected[key], rel=FORCE_TOLERANCE, abs=FORCE_FLOOR), (
            key
        )


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_baseline_physics_is_plausible(baseline: dict[str, Any], gripper: str) -> None:
    """Sanity of the recorded values, so a bad baseline is not accepted silently."""
    cases = baseline['grippers'][gripper]
    free = [cases[name] for name in cases if name.startswith('free/')]
    times = [case['motion_time'] for case in sorted(free, key=lambda case: case['speed'])]
    assert times == sorted(times, reverse=True)  # faster ramps finish sooner
    for case in free:
        assert case['contact_force'] == 0.0
    sweep = sorted(
        (case for name, case in cases.items() if '/effort=' in name),
        key=lambda case: case['effort'],
    )
    forces = [case['contact_force'] for case in sweep]
    assert forces == sorted(forces) and forces[0] > 0.0  # more effort, more squeeze
    for case in sweep:
        assert case['actuator_force'] <= case['effort'] * 1.001


def test_regenerating_writes_a_v2_file(tmp_path: Path) -> None:
    output = tmp_path / 'v2.json'
    regression.main(
        [
            '--actuation',
            'force_pid',
            '--mjcf',
            str(PACKAGE / 'mjcf'),
            '--config',
            str(PACKAGE / 'config'),
            '--output',
            str(output),
        ]
    )
    regenerated = json.loads(output.read_text(encoding='utf-8'))
    assert regenerated['baseline_version'] == 2
    assert sorted(regenerated['grippers']) == GRIPPERS

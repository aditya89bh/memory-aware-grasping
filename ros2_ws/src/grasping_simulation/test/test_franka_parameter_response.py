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
Franka hand parameter response benchmark (force_pid, headless).

Runs the Franka hand's full grid from benchmarks/gripper_parameter_response
(targets x speeds x efforts x objects) and checks how each parameter
shows in the response:

- target: free motions reach it; with an object, closing stops at the object
  and a partial close that clears the object never touches it;
- speed: the motion time and the first-contact time scale with 1 / speed,
  and do not depend on the effort in free motion;
- effort: the actuator force and the total contact force equal the effort
  once the fingers rest on the object; higher effort squeezes slightly more;
- object: wider objects are met earlier, and no grasp moves the object.

Contacts, object pose and actuator force are simulator ground truth, used
here only for evaluation.
"""

from pathlib import Path

from grasping_simulation import parameter_response
import pytest

GRIPPER = 'franka_hand'
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_ROOT.parents[2] / 'benchmarks' / 'gripper_parameter_response' / 'config.yaml'
GRID = parameter_response.load_grid(CONFIG)[GRIPPER]
CLOSED = 0.0
PARTIAL = 0.03  # clears both objects (half widths 25 and 20 mm)
STROKE = 0.04

Record = dict[str, object]


@pytest.fixture(scope='module')
def records(tmp_path_factory: pytest.TempPathFactory) -> list[Record]:
    directory = tmp_path_factory.mktemp('franka_grid')
    return parameter_response.run_grid(
        GRIPPER, GRID, directory, PACKAGE_ROOT / 'mjcf', PACKAGE_ROOT / 'config'
    )


def _select(records: list[Record], **match: object) -> list[Record]:
    return [r for r in records if all(r[key] == value for key, value in match.items())]


def _float(record: Record, key: str) -> float:
    value = record[key]
    assert isinstance(value, float)
    return value


def test_grid_covers_every_combination(records: list[Record]) -> None:
    assert len(records) == 54
    assert GRID.targets == (PARTIAL, CLOSED)


def test_free_motions_reach_the_target(records: list[Record]) -> None:
    for record in _select(records, object_name=None):
        assert record['reached'], record
        assert record['first_contact_time'] is None
        assert _float(record, 'tracking_error') < 0.06 * STROKE


def test_motion_time_follows_the_speed_not_the_effort(records: list[Record]) -> None:
    for target in GRID.targets:
        travel = abs(target - GRID.opened)
        for speed in GRID.speeds:
            times = [
                _float(r, 'motion_time')
                for r in _select(records, object_name=None, target=target, speed=speed)
            ]
            # Free motion uses far less force than the lowest effort.
            assert max(times) - min(times) < 1e-9
            assert times[0] == pytest.approx(
                0.9 * travel / speed, abs=0.02 + 0.05 * travel / speed
            )


@pytest.mark.parametrize('object_name', ['cylinder_d50', 'cube_40'])
def test_closing_stops_at_the_object(object_name: str, records: list[Record]) -> None:
    for record in _select(records, object_name=object_name, target=CLOSED):
        assert not record['reached'], record
        assert _float(record, 'final_position') > 0.015
    for record in _select(records, object_name=object_name, target=PARTIAL):
        assert record['reached'] and record['first_contact_time'] is None, record


@pytest.mark.parametrize('object_name', ['cylinder_d50', 'cube_40'])
def test_first_contact_follows_the_speed(object_name: str, records: list[Record]) -> None:
    for effort in GRID.efforts:
        contacts = [
            _float(r, 'first_contact_time')
            for r in _select(records, object_name=object_name, target=CLOSED, effort=effort)
        ]
        assert contacts == sorted(contacts, reverse=True)  # speeds ascend in the grid
        # Contact when the reference has covered the gap to the object.
        width = {'cylinder_d50': 0.05, 'cube_40': 0.04}[object_name]
        for speed, contact in zip(GRID.speeds, contacts, strict=True):
            gap = GRID.opened - width / 2
            assert contact == pytest.approx(gap / speed, abs=0.03 + 0.05 * gap / speed)


@pytest.mark.parametrize('object_name', ['cylinder_d50', 'cube_40'])
def test_effort_sets_the_grasp_force(object_name: str, records: list[Record]) -> None:
    for speed in GRID.speeds:
        grasps = _select(records, object_name=object_name, target=CLOSED, speed=speed)
        for record in grasps:
            effort = _float(record, 'effort')
            assert _float(record, 'actuator_force') == pytest.approx(effort, rel=0.02)
            # Both fingers together press with the tendon force.
            assert _float(record, 'contact_force') == pytest.approx(effort, rel=0.03)
            assert _float(record, 'object_displacement') < 1e-4
        positions = [_float(r, 'final_position') for r in grasps]
        assert positions == sorted(positions, reverse=True)  # efforts ascend
        assert positions[0] - positions[-1] < 1e-3


def test_wider_objects_are_met_earlier(records: list[Record]) -> None:
    for speed in GRID.speeds:
        cylinder, cube = (
            _float(
                _select(records, object_name=name, target=CLOSED, speed=speed, effort=20.0)[0],
                'first_contact_time',
            )
            for name in ('cylinder_d50', 'cube_40')
        )
        assert cylinder < cube

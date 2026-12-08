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
Robotiq 2F-85 parameter response benchmark (force_pid, headless).

Runs the Robotiq's full grid from benchmarks/gripper_parameter_response
(targets x speeds x efforts x objects) and checks how each parameter
shows in the response:

- target: a partial close (0.2 rad) is reached, with or without an object;
  closing fully stops at the object, or where the pads meet (about 0.78 rad)
  without one;
- speed: the motion time and the first-contact time scale with 1 / speed
  while the effort suffices;
- effort: the actuator force equals the effort once the fingers rest on the
  object, and the contact force increases with it. Low effort also limits
  speed, because the actuator damping shares the force budget
  (docs/simulation/speed-control-design.md): at 0.5 N*m the fingers cannot
  follow 1.0 or 1.5 rad/s;
- object: the wider cylinder is met earlier, and no grasp moves the object
  by more than 1 mm.

Contacts, object pose and actuator force are simulator ground truth, used
here only for evaluation.
"""

import itertools
from pathlib import Path

from grasping_simulation import parameter_response
import pytest

GRIPPER = 'robotiq_2f85'
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_ROOT.parents[2] / 'benchmarks' / 'gripper_parameter_response' / 'config.yaml'
GRID = parameter_response.load_grid(CONFIG)[GRIPPER]
PARTIAL, CLOSED = 0.2, 0.8
PADS_MEET = (0.76, 0.80)  # rad, closing without an object
LOW_EFFORT = 0.5  # N*m
# Object at rest between the pads: driver angle range (rad).
STOP = {'cylinder_d50': (0.32, 0.36), 'cube_40': (0.43, 0.46)}

Record = dict[str, object]


@pytest.fixture(scope='module')
def records(tmp_path_factory: pytest.TempPathFactory) -> list[Record]:
    directory = tmp_path_factory.mktemp('robotiq_grid')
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
    assert min(GRID.efforts) == LOW_EFFORT


def test_partial_close_is_reached_without_contact(records: list[Record]) -> None:
    for record in _select(records, target=PARTIAL):
        assert record['reached'], record
        assert record['first_contact_time'] is None


def test_motion_time_follows_the_speed_when_effort_suffices(records: list[Record]) -> None:
    travel = PARTIAL - GRID.opened
    for speed in GRID.speeds:
        for effort in GRID.efforts:
            (record,) = _select(
                records, object_name=None, target=PARTIAL, speed=speed, effort=effort
            )
            time = _float(record, 'motion_time')
            ideal = 0.9 * travel / speed
            if effort > LOW_EFFORT or speed <= min(GRID.speeds):
                assert time == pytest.approx(ideal, abs=0.04 + 0.05 * ideal), record
            else:
                # Effort-limited: the fingers lag far behind the ramp.
                assert time > 2 * ideal, record


def test_low_effort_limits_the_speed(records: list[Record]) -> None:
    for speed in GRID.speeds[1:]:
        low, high = (
            _select(records, object_name=None, target=PARTIAL, speed=speed, effort=effort)[0]
            for effort in (LOW_EFFORT, max(GRID.efforts))
        )
        assert _float(low, 'tracking_error') > 10 * _float(high, 'tracking_error')
        assert _float(low, 'motion_time') > 2 * _float(high, 'motion_time')


def test_closing_without_an_object_stops_where_the_pads_meet(records: list[Record]) -> None:
    for record in _select(records, object_name=None, target=CLOSED):
        if _float(record, 'effort') == LOW_EFFORT and _float(record, 'speed') > min(GRID.speeds):
            continue  # still closing at the end of the trial (effort-limited)
        assert not record['reached'], record
        assert PADS_MEET[0] < _float(record, 'final_position') < PADS_MEET[1], record


@pytest.mark.parametrize('object_name', sorted(STOP))
def test_effort_sets_the_grasp_force(object_name: str, records: list[Record]) -> None:
    low, high = STOP[object_name]
    for speed in GRID.speeds:
        grasps = _select(records, object_name=object_name, target=CLOSED, speed=speed)
        for record in grasps:
            assert not record['reached'], record
            assert low < _float(record, 'final_position') < high, record
            effort = _float(record, 'effort')
            assert _float(record, 'actuator_force') == pytest.approx(effort, rel=0.02)
            assert _float(record, 'object_displacement') < 1e-3
        forces = [_float(r, 'contact_force') for r in grasps]
        assert forces == sorted(forces) and forces[0] > 5.0  # efforts ascend
        positions = [_float(r, 'final_position') for r in grasps]
        assert positions == sorted(positions)  # higher effort squeezes further
        assert positions[-1] - positions[0] < 0.03


@pytest.mark.parametrize('object_name', sorted(STOP))
def test_first_contact_follows_the_speed(object_name: str, records: list[Record]) -> None:
    for effort in GRID.efforts:
        contacts = [
            _float(r, 'first_contact_time')
            for r in _select(records, object_name=object_name, target=CLOSED, effort=effort)
        ]
        # Speeds ascend in the grid; contact never comes later at a higher speed.
        assert all(b <= a + 1e-9 for a, b in itertools.pairwise(contacts))
        if effort > LOW_EFFORT:
            assert contacts[0] > contacts[1] > contacts[2]


def test_wider_objects_are_met_earlier(records: list[Record]) -> None:
    for speed in GRID.speeds:
        cylinder, cube = (
            _float(
                _select(
                    records, object_name=name, target=CLOSED, speed=speed, effort=max(GRID.efforts)
                )[0],
                'first_contact_time',
            )
            for name in ('cylinder_d50', 'cube_40')
        )
        assert cylinder < cube

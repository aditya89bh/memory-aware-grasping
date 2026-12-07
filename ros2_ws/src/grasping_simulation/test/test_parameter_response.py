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
The parameter response experiment tooling (grasping_simulation.parameter_response).

The shipped grid (benchmarks/gripper_parameter_response/config.yaml) is
read and expanded in a fixed order, invalid grids are refused, and a trial
is deterministic. The grids themselves are run by the per-gripper benchmark
tests.
"""

from pathlib import Path

from grasping_simulation import parameter_response
from grasping_simulation.parameter_response import GripperGrid, Trial
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY = PACKAGE_ROOT.parents[2]
CONFIG = REPOSITORY / 'benchmarks' / 'gripper_parameter_response' / 'config.yaml'


def test_shipped_grid_varies_every_parameter() -> None:
    grids = parameter_response.load_grid(CONFIG)
    assert set(grids) == {'franka_hand', 'robotiq_2f85'}
    for gripper, grid in grids.items():
        assert len(grid.targets) >= 2
        assert len(grid.speeds) >= 3
        assert len(grid.efforts) >= 3
        assert None in grid.objects and len(grid.objects) >= 3
        trials = list(parameter_response.trials(gripper, grid))
        assert len(trials) == len(set(trials)) == 2 * 3 * 3 * 3
        assert trials == list(parameter_response.trials(gripper, grid))  # fixed order


@pytest.mark.parametrize(
    ('text', 'message'),
    [
        ('grippers: {gizmo: {}}', 'unknown gripper'),
        (
            'grippers: {franka_hand: {opened: 0.04, targets: [0], speeds: [0.1], '
            'efforts: [5], objects: [teapot], tolerance: 0.002, hold: 1}}',
            'unknown object',
        ),
    ],
)
def test_invalid_grids_are_refused(text: str, message: str, tmp_path: Path) -> None:
    path = tmp_path / 'grid.yaml'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(ValueError, match=message):
        parameter_response.load_grid(path)


def test_a_trial_is_deterministic(tmp_path: Path) -> None:
    grid = GripperGrid(
        opened=0.04,
        targets=(0.0,),
        speeds=(0.1,),
        efforts=(20.0,),
        objects=('cylinder_d50',),
        tolerance=0.002,
        hold=0.5,
    )
    trial = Trial('franka_hand', 'cylinder_d50', 0.0, 0.1, 20.0)
    first, second = (
        parameter_response.run_trial(
            trial, grid, tmp_path, PACKAGE_ROOT / 'mjcf', PACKAGE_ROOT / 'config'
        )
        for _ in range(2)
    )
    assert first == second
    assert first.first_contact_time is not None
    assert not first.reached  # the object stops the fingers

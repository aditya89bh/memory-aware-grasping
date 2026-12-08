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

"""Speed and effort demo: output files and what the runs show (MUJOCO_GL=egl)."""

import json
from pathlib import Path
import shutil

from grasping_simulation import parameter_demo
import pytest

PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def rendered(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, list[Path]]:
    output = tmp_path_factory.mktemp('parameter_demo')
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(shutil, 'which', lambda _: None)  # no video: fast, deterministic
        written, _ = parameter_demo.render_parameter_demos(
            output, ['franka_hand'], (48, 36), PACKAGE / 'mjcf', PACKAGE / 'config'
        )
    return output, written


def test_writes_stills_and_summary(rendered: tuple[Path, list[Path]]) -> None:
    output, written = rendered
    expected = {output / f'franka_hand_{name}.png' for name in ('speed', 'effort')}
    assert set(written) == {*expected, output / 'summary.json'}


def test_runs_show_the_parameters(rendered: tuple[Path, list[Path]]) -> None:
    output, _ = rendered
    runs = json.loads((output / 'summary.json').read_text(encoding='utf-8'))
    speed = [run for run in runs if run['demo'] == 'speed']
    effort = [run for run in runs if run['demo'] == 'effort']
    assert [run['speed'] for run in speed] == list(parameter_demo.SPEEDS['franka_hand'])
    times = [run['motion_time'] for run in speed]
    assert times == sorted(times, reverse=True)  # faster limit, shorter motion
    assert [run['effort'] for run in effort] == list(parameter_demo.EFFORTS['franka_hand'])
    drops = [run['drop'] for run in effort]
    assert drops[0] > 0.02  # the weakest grasp loses the loaded object
    assert all(drop < 0.002 for drop in drops[1:])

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
Run the gripper parameter response experiments and write the results.

Each gripper's grid (config.yaml) is run headless with
grasping_simulation.parameter_response. One JSON file per gripper is
written to the output directory. It records the configuration, the code
revision (and whether the working tree had uncommitted changes), the
environment, and one record per trial.

Needs the ROS 2 workspace built and sourced (grasping_simulation) and the
dev virtualenv (MuJoCo Python bindings):

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python benchmarks/gripper_parameter_response/run.py [--gripper franka_hand]

``--require-clean`` refuses to run on a working tree with uncommitted
changes, so that the recorded code revision describes the code that ran
(used by CI).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import platform
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from grasping_simulation import parameter_response
import mujoco

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
DEFAULT_OUTPUT = REPOSITORY / 'results' / 'gripper_parameter_response'


def _git(*arguments: str) -> str:
    completed = subprocess.run(
        ['git', *arguments], cwd=REPOSITORY, capture_output=True, text=True, check=False
    )
    return completed.stdout.strip()


def main(argv: list[str] | None = None) -> None:
    """Run the configured grids and write one result file per gripper."""
    parser = argparse.ArgumentParser(description='Run the gripper parameter response experiments.')
    parser.add_argument('--config', type=Path, default=HERE / 'config.yaml')
    parser.add_argument('--gripper', action='append', help='only this gripper (repeatable)')
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        '--require-clean', action='store_true', help='fail if the working tree has changes'
    )
    arguments = parser.parse_args(argv)
    if arguments.require_clean and _git('status', '--porcelain'):
        parser.error('the working tree has uncommitted changes')
    share = Path(get_package_share_directory('grasping_simulation'))
    grids = parameter_response.load_grid(arguments.config)
    selected = arguments.gripper or sorted(grids)
    arguments.output.mkdir(parents=True, exist_ok=True)
    provenance = {
        'config': str(arguments.config.resolve().relative_to(REPOSITORY)),
        'code_revision': _git('rev-parse', 'HEAD'),
        'uncommitted_changes': bool(_git('status', '--porcelain')),
        'environment': {
            'python': platform.python_version(),
            'mujoco': mujoco.__version__,
            'platform': platform.platform(),
        },
        'model': 'headless replica of the force_pid loop (grasping_simulation.force_control)',
    }
    with tempfile.TemporaryDirectory() as scratch:
        for gripper in selected:
            records = parameter_response.run_grid(
                gripper, grids[gripper], Path(scratch), share / 'mjcf', share / 'config'
            )
            path = arguments.output / f'{gripper}.json'
            content = {'gripper': gripper, **provenance, 'trials': records}
            path.write_text(json.dumps(content, indent=1) + '\n', encoding='utf-8')
            print(f'{gripper}: {len(records)} trials -> {path}')


if __name__ == '__main__':
    main()

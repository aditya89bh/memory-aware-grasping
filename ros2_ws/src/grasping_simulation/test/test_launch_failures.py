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
Failure handling: the simulation launch stops when it cannot start.

mujoco_ros2_control 0.1.4 logs a fatal error but keeps its node running when
the hardware fails to initialise (here: a missing MJCF file). The launch file
must detect this (the controller spawner fails) and shut down instead of
hanging. `ros2 launch` reports a requested shutdown with exit code 0, so the
test checks that the launch terminates in bounded time and that the log shows
the cause and the failed spawner.
"""

import re
import subprocess

SPAWNER_TIMEOUT_S = 5
LAUNCH_DEADLINE_S = 60


def test_missing_model_shuts_the_launch_down() -> None:
    result = subprocess.run(
        [
            'ros2',
            'launch',
            'grasping_simulation',
            'simulation.launch.py',
            'system:=slider_fixture',
            'mujoco_model:=/nonexistent/model.xml',
            f'controller_manager_timeout:={SPAWNER_TIMEOUT_S}',
        ],
        capture_output=True,
        text=True,
        timeout=LAUNCH_DEADLINE_S,
        check=False,
    )
    log = result.stdout + result.stderr
    assert "MuJoCo model file '/nonexistent/model.xml' does not exist" in log, log
    assert re.search(r'\[ERROR\] \[spawner-\d+\]: process has died .*exit code 1', log), log


def test_unknown_system_is_rejected() -> None:
    result = subprocess.run(
        ['ros2', 'launch', 'grasping_simulation', 'simulation.launch.py', 'system:=no_such'],
        capture_output=True,
        text=True,
        timeout=LAUNCH_DEADLINE_S,
        check=False,
    )
    assert result.returncode != 0
    assert "unknown system 'no_such'" in result.stdout + result.stderr

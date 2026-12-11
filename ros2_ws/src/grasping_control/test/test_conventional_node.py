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
"""The conventional grasping node's settings and trial loop (no ROS)."""

import json
from pathlib import Path

from grasping_control.application.node import (
    ConfigurationError,
    EXIT_OK,
    EXIT_RECOVERY_REQUIRED,
    NodeSettings,
    run_trials,
    wait_until_ready,
)
from grasping_control.application.recording import TrialRecorder
from grasping_control.application.selection import TaskContext
from grasping_control.application.state import SessionState
import pytest
from test_conventional_controller import _lost, _rig, GRIPPERS


def test_settings_default_to_one_trial_on_the_trajectory_backend() -> None:
    settings = NodeSettings('franka_hand')
    (context,) = settings.contexts()
    assert (settings.backend, context.trial_id, context.object_category) == (
        'trajectory',
        'trial-1',
        None,
    )
    assert not context.release_after
    assert settings.command_action == '/gripper/command'
    assert settings.joint_states_topic == '/joint_states'
    assert settings.experience_db == ''  # experiences are not recorded by default


def test_declared_category_and_prefix_reach_every_context() -> None:
    settings = NodeSettings(
        'robotiq_2f85', object_category='small', trials=3, trial_prefix='run', release_after=True
    )
    contexts = settings.contexts()
    assert [c.trial_id for c in contexts] == ['run-1', 'run-2', 'run-3']
    assert {c.object_category for c in contexts} == {'small'}
    assert all(c.release_after for c in contexts)


@pytest.mark.parametrize(
    'values, match',
    [
        ({'gripper': ''}, 'required'),
        ({'backend': 'parallel_gripper'}, 'no conventional profiles'),
        ({'trials': 0}, 'at least 1'),
        ({'trials': 2}, 'needs release_after'),
        ({'trial_prefix': ''}, 'trial_prefix'),
        ({'startup_timeout_s': 0.0}, 'positive'),
        ({'ready_service': ''}, 'ready_service'),
    ],
)
def test_unrunnable_settings_are_refused(values: dict[str, object], match: str) -> None:
    with pytest.raises(ConfigurationError, match=match):
        NodeSettings(**{'gripper': 'franka_hand', **values})  # type: ignore[arg-type]


@pytest.mark.parametrize('name', GRIPPERS)
def test_every_trial_runs_and_is_recorded(name: str, tmp_path: Path) -> None:
    rig = _rig(name)
    recorder = TrialRecorder(tmp_path / 'trials.jsonl', {'seed': 0})
    contexts = NodeSettings(
        name, object_category='medium', trials=3, release_after=True
    ).contexts()
    logged: list[str] = []
    summary = run_trials(rig.controller, contexts, recorder.write, logged.append)
    assert summary.exit_status == EXIT_OK and not summary.stopped
    assert [t.record.trial_id for t in summary.trials] == ['trial-1', 'trial-2', 'trial-3']
    lines = (tmp_path / 'trials.jsonl').read_text(encoding='utf-8').splitlines()
    assert [json.loads(line)['trial_id'] for line in lines] == ['trial-1', 'trial-2', 'trial-3']
    assert len(logged) == 3 and all('application outcome' in line for line in logged)
    assert not rig.session.engaged  # each trial released, as the task asked


def test_trials_stop_when_the_session_requires_recovery() -> None:
    rig = _rig('robotiq_2f85')
    rig.gripper.script = [lambda g: False, _lost]
    contexts = [TaskContext(f'trial-{i}', 'medium', release_after=True) for i in (1, 2, 3)]
    logged: list[str] = []
    summary = run_trials(rig.controller, contexts, log=logged.append)
    assert len(summary.trials) == 1 and summary.exit_status == EXIT_RECOVERY_REQUIRED
    assert 'requires recovery' in summary.stopped and '2 trial(s) not run' in summary.stopped
    assert rig.session.state.state is SessionState.RECOVERY_REQUIRED  # never recovered here
    assert len(rig.gripper.sent) == 2  # no release, no further trial


def test_trials_stop_when_the_grip_is_kept() -> None:
    rig = _rig('franka_hand')
    contexts = [TaskContext('trial-1', 'medium'), TaskContext('trial-2', 'medium')]
    summary = run_trials(rig.controller, contexts, log=lambda _: None)
    assert len(summary.trials) == 1 and 'grip is kept' in summary.stopped
    assert rig.session.engaged and len(rig.gripper.sent) == 2


class _Transport:
    def __init__(self, ready_after: float) -> None:
        self.ready_after = ready_after
        self.now = 0.0

    def readiness(self) -> str:
        return '' if self.now >= self.ready_after else 'gateway readiness not yet known'


def test_startup_waits_for_the_gateway_within_the_timeout() -> None:
    rig = _rig('franka_hand')
    transport = _Transport(ready_after=1.0)

    def sleep(dt: float) -> None:
        transport.now += dt

    ready = wait_until_ready(transport, rig.session, 5.0, lambda: transport.now, sleep)
    assert ready == '' and transport.now >= 1.0
    late = _Transport(ready_after=10.0)
    why = wait_until_ready(
        late, rig.session, 2.0, lambda: late.now, lambda dt: setattr(late, 'now', late.now + dt)
    )
    assert why == 'gateway readiness not yet known'


def test_startup_needs_a_current_aperture() -> None:
    rig = _rig('franka_hand')
    rig.gripper.observations.time += 5.0  # the last joint state is now stale
    transport = _Transport(ready_after=0.0)
    clock = [0.0]
    why = wait_until_ready(
        transport,
        rig.session,
        1.0,
        lambda: clock[0],
        lambda dt: clock.__setitem__(0, clock[0] + dt),
    )
    assert why.startswith('aperture observation is stale')

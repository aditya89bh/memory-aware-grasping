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
Memory-aware activation under the simulation-supervised policy (05F C12).

Context -> retrieve -> assess -> select -> constrain ->
the frozen adaptive controller, or the frozen baseline when memory is
insufficient. The low-level control is the adaptive controller's,
unchanged: only the initial effort differs. Labels are fixtures.
"""

from __future__ import annotations

from pathlib import Path

from grasping_control.application.memory_aware import BASELINE, MemoryAwareController
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.eligibility_policy import load_eligibility_policy
from grasping_control.memory.recommendation import MEMORY
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import baseline, decision_time, FROZEN, SELECTION, trial
from test_adaptive_controller import GRIPPERS, rig
from test_eligibility_sim_supervised import _store, POLICY_FILE
from test_memory_aware_controller import _behaviour, _task

POLICY = load_eligibility_policy(POLICY_FILE)


def _advisor(store: SqliteExperienceStore, gripper: str, policy: bool = True) -> MemoryAdvisor:
    return MemoryAdvisor(
        store,
        SELECTION,
        FROZEN,
        gripper,
        'trajectory',
        clock=lambda: decision_time(gripper),
        policy=POLICY if policy else None,
    )


def _grasp_effort(result: object) -> float:
    grasp = next(
        r
        for r in result.record.results  # type: ignore[attr-defined]
        if r.request.operation.value == 'grasp'
    )
    return float(grasp.request.effort.value)


@GRIPPERS
def test_supervised_memory_sets_only_the_initial_effort(tmp_path: Path, name: str) -> None:
    effort = baseline(name).parameters.initial_effort * 1.1  # type: ignore[operator]
    trials = [trial(n, name, effort=effort) for n in (1, 2, 3)]
    store = _store(tmp_path / 'm.db', [(t, 'retained') for t in trials])
    adaptive = rig(name).controller.with_config(FROZEN)
    result = MemoryAwareController(adaptive, _advisor(store, name)).run(_task())
    assert result.source == MEMORY and _grasp_effort(result) == effort
    assert result.advice is not None
    record = result.advice.record()
    eligibility = record['eligibility']
    assert isinstance(eligibility, dict)
    assert eligibility['version'] == 'memory-eligibility/2+sim-supervised'
    # The frozen run differs only in the initial effort.
    frozen = MemoryAwareController(
        rig(name).controller.with_config(FROZEN), _advisor(store, name, policy=False)
    ).run(_task())
    assert frozen.source == BASELINE
    changed, unchanged = _behaviour(result), _behaviour(frozen)
    assert changed['states'] == unchanged['states']
    assert changed['termination'] == unchanged['termination']
    before, after = changed['initial'], unchanged['initial']
    assert isinstance(before, dict) and isinstance(after, dict)
    assert {k: v for k, v in before.items() if 'effort' not in k} == {
        k: v for k, v in after.items() if 'effort' not in k
    }


@GRIPPERS
def test_insufficient_supervised_memory_runs_the_frozen_baseline(
    tmp_path: Path, name: str
) -> None:
    effort = baseline(name).parameters.initial_effort * 1.1  # type: ignore[operator]
    trials = [trial(n, name, effort=effort) for n in (1, 2)]
    store = _store(tmp_path / 'm.db', [(t, 'retained') for t in trials])
    result = MemoryAwareController(
        rig(name).controller.with_config(FROZEN), _advisor(store, name)
    ).run(_task())
    assert result.source == BASELINE
    assert _grasp_effort(result) == baseline(name).parameters.initial_effort
    assert result.advice is not None
    reasons = result.advice.record()['reasons']
    assert isinstance(reasons, list) and 'insufficient evidence' in reasons[0]

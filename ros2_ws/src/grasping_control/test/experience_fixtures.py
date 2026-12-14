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

"""Experiences from real application trial records (kinematic rigs), for the memory tests."""

from __future__ import annotations

import copy
import json
from pathlib import Path
import sqlite3
from typing import Any

from grasping_control.application.recording import run_metadata, trial_record
from grasping_control.application.selection import TaskContext
from grasping_control.memory.context import ContextSource, ContextValue
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import Experience
from test_adaptive_controller import _adaptive
from test_grasp_policy import _conventional

# A harness-style trial id that names an evaluation scenario (object, mass,
# friction, load): it must never reach an experience.
SCENARIO_TRIAL = 'v2-{gripper}-cyl_s040_h060_m0250_f050-r{repetition}-down_10n'
SIMULATION = {'execution': ContextValue(ContextSource.DECLARED, 'simulation')}
METADATA = run_metadata(
    extra={
        'harness': 'benchmarks/adaptive_grasping/benchmark.py',
        'benchmark': 'adaptive-grasping-benchmark/1',
        'policy': 'adaptive',
    }
)


def adaptive_record(
    gripper: str = 'franka_hand', category: str | None = 'medium', repetition: int = 0
) -> dict[str, Any]:
    """Return the trial record of one adaptive trial on a kinematic gripper."""
    context: dict[str, object] = {
        'trial_id': SCENARIO_TRIAL.format(gripper=gripper, repetition=repetition)
    }
    if category is not None:
        context['object_category'] = category
    trial = _adaptive(gripper).run(**context)
    return copy.deepcopy(trial_record(trial, METADATA))


def conventional_record(repetition: int = 0) -> dict[str, Any]:
    """Return the trial record of one conventional (Franka) trial."""
    trial_id = SCENARIO_TRIAL.format(gripper='franka_hand', repetition=repetition)
    trial = _conventional().run(
        TaskContext.from_mapping({'trial_id': trial_id, 'object_category': 'medium'})
    )
    return copy.deepcopy(trial_record(trial, METADATA))


def adaptive_experience(
    gripper: str = 'franka_hand', category: str | None = 'medium', repetition: int = 0
) -> Experience:
    """Return the experience of one adaptive trial."""
    return convert(adaptive_record(gripper, category, repetition), SIMULATION)


# The experience store the 04C recording run wrote (database schema 2,
# grasp-experience/1): real historical data, committed as an SQL dump.
HISTORICAL_DUMP = (
    Path(__file__).resolve().parents[4]
    / 'results'
    / 'experience_memory'
    / 'recording_run'
    / 'experiences.sql'
)


def historical_database(path: Path) -> Path:
    """Restore the historical (version-2, grasp-experience/1) store at ``path``."""
    assert HISTORICAL_DUMP.is_file(), f'{HISTORICAL_DUMP} is part of the repository'
    with sqlite3.connect(path) as raw:
        raw.executescript(HISTORICAL_DUMP.read_text(encoding='utf-8'))
    return path


def historical_payloads() -> list[dict[str, Any]]:
    """Return the historical grasp-experience/1 payloads, by experience id."""
    raw = sqlite3.connect(':memory:')
    raw.executescript(HISTORICAL_DUMP.read_text(encoding='utf-8'))
    rows = raw.execute('SELECT payload FROM experiences ORDER BY experience_id').fetchall()
    raw.close()
    return [json.loads(row[0]) for row in rows]

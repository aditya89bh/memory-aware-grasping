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
Regression: insufficient evidence decides exactly as the frozen adaptive controller (05A C24).

For both grippers, the real memory advisor over a real SQLite store, for
every kind of insufficient, incompatible, conflicting, unsafe or
unavailable evidence, must leave the memory-aware controller issuing the
same commands, in the same states, with the same decisions and the same
parameters as the frozen adaptive controller run directly on the same
task. Only the memory provenance differs.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
import sqlite3

from grasping_control.application.memory_aware import BASELINE, MemoryAwareController
from grasping_control.memory.confirmation import ConfirmationPolicy
from grasping_control.memory.evidence import MeasurementValidity
from grasping_control.memory.experience import Experience
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from memory_fixtures import baseline, confirmed, FAILURE, FROZEN, SUCCESS, trial
import pytest
from test_adaptive_controller import GRIPPERS, rig
from test_memory_aware_controller import _advisor, _behaviour, _task
from test_memory_recommendation import _store, Entries

OTHER = {'franka_hand': 'robotiq_2f85', 'robotiq_2f85': 'franka_hand'}


def _effort(gripper: str, factor: float) -> float:
    value = baseline(gripper).parameters.initial_effort
    assert value is not None
    return value * factor


def _successes(*trials: Experience) -> Entries:
    return [(t, confirmed(t, SUCCESS)) for t in trials]


def _empty(g: str) -> Entries:
    return []


def _unknown_only(g: str) -> Entries:
    return [(trial(n, g), ()) for n in range(1, 8)]


def _two_successes(g: str) -> Entries:
    return _successes(trial(1, g), trial(2, g))


def _conflicting(g: str) -> Entries:
    return [(t, confirmed(t, SUCCESS, FAILURE)) for t in (trial(n, g) for n in (1, 2, 3))]


def _nearby_failure(g: str) -> Entries:
    failure = trial(4, g)
    return [*_successes(*(trial(n, g) for n in (1, 2, 3))), (failure, confirmed(failure, FAILURE))]


def _invalid_observations(g: str) -> Entries:
    invalid = MeasurementValidity(10, 0, 10, 'invalid', True)
    return _successes(*(replace(trial(n, g), measurement_validity=invalid) for n in (1, 2, 3)))


def _other_gripper(g: str) -> Entries:
    return _successes(*(trial(n, OTHER[g]) for n in (1, 2, 3)))


def _out_of_band(g: str) -> Entries:
    return _successes(*(trial(n, g, effort=_effort(g, 1.25)) for n in (1, 2, 3)))


def _unbounded_change(g: str) -> Entries:
    speed = baseline(g).parameters.contact_speed
    assert speed is not None
    return _successes(*(trial(n, g, contact_speed=speed * 0.5) for n in (1, 2, 3)))


def _low_similarity(g: str) -> Entries:
    far = {'grip_width_m': None, 'mass_kg': None, 'friction': None, 'shape': None}
    return _successes(*(trial(n, g, objects=far) for n in (1, 2, 3)))  # type: ignore[arg-type]


CASES: dict[str, Callable[[str], Entries]] = {
    'empty memory': _empty,
    'unknown outcomes only': _unknown_only,
    'two confirmed successes': _two_successes,
    'conflicting confirmations': _conflicting,
    'a nearby confirmed failure': _nearby_failure,
    'invalid observations': _invalid_observations,
    'another gripper': _other_gripper,
    'efforts outside the band': _out_of_band,
    'an unbounded parameter change': _unbounded_change,
    'missing declarations': _low_similarity,
}


def _frozen_behaviour(name: str) -> dict[str, object]:
    """Return what the frozen adaptive controller does on the same task, with memory off."""
    return _behaviour(MemoryAwareController(rig(name).controller.with_config(FROZEN)).run(_task()))


def _memory_behaviour(name: str, store: SqliteExperienceStore) -> tuple[str, dict[str, object]]:
    controller = MemoryAwareController(
        rig(name).controller.with_config(FROZEN), _advisor(store, name)
    )
    trial = controller.run(_task())
    return trial.source, _behaviour(trial)


@GRIPPERS
@pytest.mark.parametrize('case', sorted(CASES))
def test_insufficient_evidence_decides_as_the_frozen_adaptive_controller(
    tmp_path: Path, name: str, case: str
) -> None:
    store = _store(tmp_path / 'memory.db', CASES[case](name))
    source, behaviour = _memory_behaviour(name, store)
    assert source == BASELINE
    assert behaviour == _frozen_behaviour(name)


@GRIPPERS
def test_unauthorised_confirmations_decide_as_the_frozen_adaptive_controller(
    tmp_path: Path, name: str
) -> None:
    entries = _successes(*(trial(n, name, effort=_effort(name, 1.1)) for n in (1, 2, 3)))
    store = _store(tmp_path / 'memory.db', entries, ConfirmationPolicy())
    source, behaviour = _memory_behaviour(name, store)
    assert source == BASELINE
    assert behaviour == _frozen_behaviour(name)


@GRIPPERS
def test_a_database_failure_decides_as_the_frozen_adaptive_controller(
    tmp_path: Path, name: str
) -> None:
    entries = _successes(*(trial(n, name, effort=_effort(name, 1.1)) for n in (1, 2, 3)))
    store = _store(tmp_path / 'memory.db', entries)
    with sqlite3.connect(tmp_path / 'memory.db') as connection:
        connection.execute('DROP TABLE confirmations')
    source, behaviour = _memory_behaviour(name, store)
    assert source == BASELINE
    assert behaviour == _frozen_behaviour(name)


@GRIPPERS
def test_the_same_store_with_enough_evidence_does_change_the_initial_effort(
    tmp_path: Path, name: str
) -> None:
    """Guard: the cases above fall back for their own reason, not because memory never acts."""
    effort = _effort(name, 1.1)
    entries = _successes(*(trial(n, name, effort=effort) for n in (1, 2, 3)))
    source, behaviour = _memory_behaviour(name, _store(tmp_path / 'memory.db', entries))
    assert source != BASELINE
    assert behaviour != _frozen_behaviour(name)

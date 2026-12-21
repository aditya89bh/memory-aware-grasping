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

"""The holding-effort factorial collection (experience-collection-config/2, 06B)."""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from pathlib import Path

from grasping_control.application.adaptive_config import INTERVAL_APPLIED, load_adaptive_config
from grasping_control.application.collection import (
    check,
    CollectionError,
    load_collection_config,
    plan,
    SCHEMA_2,
    SIM_SUPERVISED,
    with_efforts,
)
import pytest
from test_experience_collection import _variant, ADAPTIVE, BAND, CATALOG, CONFIG, SIM_FILE

FACTORIAL = CONFIG / 'experience_collection_hold_factorial.yaml'
LOADS = ('down_2n5', 'down_5n', 'down_10n', 'lateral_2n5')


def _scenario_ids(gripper: str) -> list[str]:
    """60 synthetic development contexts: 15 objects x 4 loads, ids ending in the load."""
    return [f'v2/{gripper}/object_{o:02d}/r0/{load}' for o in range(15) for load in LOADS]


def test_the_factorial_is_approved_supervised_and_passes_the_checks() -> None:
    config = load_collection_config(FACTORIAL)
    assert (config.schema, config.mode, config.status) == (SCHEMA_2, SIM_SUPERVISED, 'approved')
    assert config.approval is not None and 'section 3.4' in config.approval['reference']
    assert config.split == 'development' and config.repetitions == (0,)
    assert check(config, ADAPTIVE, BAND) == []
    record = config.to_record()
    cells = record['grippers']['franka_hand']['cells']  # type: ignore[index]
    assert [c['stage'] for c in cells] == ['A', 'B']


def test_the_plan_is_the_declared_360_trials() -> None:
    config = load_collection_config(FACTORIAL)
    trials = plan(config, {g: _scenario_ids(g) for g in config.grippers})
    assert len(trials) == config.expected_trials == 360
    franka = [t for t in trials if t.gripper == 'franka_hand']
    combos = Counter((t.initial_effort, t.hold_effort) for t in franka)
    assert combos == {
        (20.0, 20.0): 60,
        (20.0, 40.0): 60,
        (16.0, 20.0): 15,
        (16.0, 40.0): 15,
        (24.0, 20.0): 15,
        (24.0, 40.0): 15,
    }
    stage_b = {t.scenario_id for t in franka if t.initial_effort != 20.0}
    assert all(s.endswith('/down_10n') for s in stage_b) and len(stage_b) == 15
    robotiq = Counter((t.initial_effort, t.hold_effort) for t in trials if t.hold_effort)
    assert robotiq[(2.5, 4.5)] == 60 and robotiq[(3.0, 2.5)] == 15
    assert len({t.trial_key for t in trials}) == 360


def test_the_order_is_seeded_and_keeps_scenarios_together() -> None:
    config = load_collection_config(FACTORIAL)
    first = plan(config, {'franka_hand': _scenario_ids('franka_hand')})
    again = plan(config, {'franka_hand': _scenario_ids('franka_hand')})
    assert first == again
    order = [t.scenario_id for t in first]
    assert order == sorted(order, key=_scenario_ids('franka_hand').index)


def test_with_efforts_changes_only_the_two_efforts() -> None:
    changed = with_efforts(ADAPTIVE, 'franka_hand', 24.0, 40.0)
    before = ADAPTIVE.parameters('franka_hand', 'trajectory')
    after = changed.parameters('franka_hand', 'trajectory')
    assert (after.contact_effort.value, after.hold_effort.value) == (24.0, 40.0)
    assert after.hold_effort.unit == before.hold_effort.unit
    restored = replace(after, contact_effort=before.contact_effort, hold_effort=before.hold_effort)
    assert restored == before
    assert (changed.version, changed.sha256) == (ADAPTIVE.version, ADAPTIVE.sha256)
    with pytest.raises(CollectionError, match='hold 45'):
        with_efforts(ADAPTIVE, 'franka_hand', 20.0, 45.0)


def test_check_refuses_a_hold_outside_the_range_or_another_hold_baseline(tmp_path: Path) -> None:
    path = _variant(
        tmp_path,
        {
            'grippers.franka_hand.cells': [
                {'stage': 'A', 'initial_efforts': [20.0], 'hold_efforts': [20.0, 45.0]}
            ],
            'grippers.franka_hand.hold_baseline': 35.0,
        },
        FACTORIAL,
    )
    problems = check(load_collection_config(path), ADAPTIVE, BAND)
    assert any('hold 45 outside the effort range' in p for p in problems)
    assert any('hold baseline 35.0 is not 30' in p for p in problems)


@pytest.mark.parametrize(
    'change',
    [
        {'policy.varied': 'initial_effort'},
        {'mode': 'autonomous-confirmation'},
        {'grippers.franka_hand.cells': []},
        {'grippers.franka_hand.cells': [{'stage': 'A', 'initial_efforts': [20.0]}]},
        {
            'grippers.franka_hand.cells': [
                {'stage': 'A', 'initial_efforts': [20.0], 'hold_efforts': [40.0, 20.0]}
            ]
        },
    ],
)
def test_malformed_factorials_are_refused(tmp_path: Path, change: dict[str, object]) -> None:
    with pytest.raises(CollectionError):
        load_collection_config(_variant(tmp_path, change, FACTORIAL))


def test_schema_1_collections_are_unchanged() -> None:
    config = load_collection_config(SIM_FILE)
    trials = plan(config, {g: _scenario_ids(g) for g in config.grippers})
    assert len(trials) == 600 and all(t.hold_effort is None for t in trials)
    assert '/hold_' not in trials[0].trial_key


# -- the re-collection under controller 1.1.0 (06B follow-up) --------------------

INTERVAL = CONFIG / 'experience_collection_hold_interval.yaml'


def test_the_recollection_declares_controller_1_1_0_and_passes_its_checks() -> None:
    config = load_collection_config(INTERVAL)
    assert (config.schema, config.status, config.split, config.repetitions) == (
        SCHEMA_2,
        'approved',
        'development',
        (0,),
    )
    assert (config.configuration, config.configuration_version) == (
        'adaptive_controllers_interval.yaml',
        '1.1.0',
    )
    adaptive = load_adaptive_config(CATALOG, CONFIG / config.configuration, CONFIG)
    assert all(p.interval_from == INTERVAL_APPLIED for p in adaptive.controllers.values())
    assert check(config, adaptive, BAND) == []
    assert check(config, ADAPTIVE, BAND) != []  # not the 1.0.0 file


def test_the_recollection_is_every_high_hold_cell_of_the_factorial() -> None:
    factorial, again = load_collection_config(FACTORIAL), load_collection_config(INTERVAL)
    high = {'franka_hand': 40.0, 'robotiq_2f85': 4.5}
    for gripper, hold in high.items():
        ids = {gripper: _scenario_ids(gripper)}
        before = {t.trial_key for t in plan(factorial, ids) if t.hold_effort == hold}
        after = plan(again, ids)
        assert {t.trial_key for t in after} == before and len(after) == 90
    assert again.expected_trials == 180

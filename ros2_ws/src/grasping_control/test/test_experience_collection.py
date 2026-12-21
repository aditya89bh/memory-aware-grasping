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

"""Tests of the experience-history collection grid (05B C10)."""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from pathlib import Path

from grasping_control.application import collection
from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.application.collection import (
    check,
    CollectionError,
    grid_order,
    load_collection_config,
    plan,
    with_initial_effort,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_control.memory.selection_config import load_selection_config
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
FILE = CONFIG / 'experience_collection.yaml'
SIM_FILE = CONFIG / 'experience_collection_sim_supervised.yaml'
ADAPTIVE = load_adaptive_config(CATALOG, CONFIG / 'adaptive_controllers.yaml', CONFIG)
BAND = float(
    load_selection_config(CONFIG / 'memory_selection.yaml').eligibility['initial_effort_band']
)


def _scenario_ids(gripper: str, count: int = 60) -> list[str]:
    return [f'v2/{gripper}/object_{i:02d}/r0/load' for i in range(count)]


def _variant(tmp_path: Path, change: dict[str, object], base: Path = FILE) -> Path:
    data = yaml.safe_load(base.read_text(encoding='utf-8'))
    for dotted, value in change.items():
        if value is None:
            data.pop(dotted)
            continue
        target = data
        *keys, last = dotted.split('.')
        for key in keys:
            target = target[key]
        target[last] = value
    path = tmp_path / 'collection.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return path


def test_declared_grid_matches_the_protocol() -> None:
    config = load_collection_config(FILE)
    assert config.version == '1.0.0'
    assert config.status == 'declared'  # not approved to run
    assert config.grippers['franka_hand'].initial_efforts == (16.0, 18.0, 20.0, 22.0, 24.0)
    assert config.grippers['franka_hand'].unit == 'N'
    assert config.grippers['robotiq_2f85'].initial_efforts == (2.0, 2.25, 2.5, 2.75, 3.0)
    assert config.grippers['robotiq_2f85'].unit == 'N*m'
    assert config.split == 'development'
    assert config.repetitions == (0,)
    assert config.order_seed == 2026
    assert config.expected_trials == 600
    assert len(config.sha256) == 64


def test_grid_is_relative_to_the_frozen_baseline() -> None:
    config = load_collection_config(FILE)
    for name, grid in config.grippers.items():
        baseline = ADAPTIVE.parameters(name, 'trajectory').contact_effort.value
        assert grid.baseline == baseline
        ratios = [round(v / baseline, 6) for v in grid.initial_efforts]
        assert ratios == [0.8, 0.9, 1.0, 1.1, 1.2]


def test_grid_passes_the_checks() -> None:
    assert check(load_collection_config(FILE), ADAPTIVE, BAND) == []


def test_check_refuses_a_value_outside_the_memory_band(tmp_path: Path) -> None:
    path = _variant(tmp_path, {'grippers.franka_hand.initial_efforts': [14.0, 20.0, 24.0]})
    problems = check(load_collection_config(path), ADAPTIVE, BAND)
    assert problems == ['franka_hand: 14 outside the +/-20% band']


def test_check_refuses_another_unit_or_baseline(tmp_path: Path) -> None:
    path = _variant(
        tmp_path,
        {'grippers.robotiq_2f85.unit': 'N', 'grippers.robotiq_2f85.baseline': 2.25},
    )
    problems = check(load_collection_config(path), ADAPTIVE, BAND)
    assert any('driver_torque_limit [N]' in p for p in problems)
    assert any('baseline 2.25 is not 2.5' in p for p in problems)


def test_check_refuses_another_adaptive_configuration() -> None:
    config = load_collection_config(FILE)
    changed = replace(ADAPTIVE, sha256='0' * 64, version='1.0.1')
    problems = check(config, changed, BAND)
    assert 'the adaptive configuration file differs from the declared SHA-256' in problems
    assert 'adaptive configuration 1.0.1 is not 1.0.0' in problems
    assert check(config, replace(ADAPTIVE, status='seed'), BAND)


@pytest.mark.parametrize(
    'change',
    [
        {'schema': 'experience-collection-config/0'},
        {'status': 'running'},
        {'policy.varied': 'hold_effort'},
        {'scenarios.split': 'validation'},
        {'scenarios.repetitions': []},
        {'grippers.franka_hand.initial_efforts': [20.0, 18.0]},
        {'grippers.franka_hand.initial_efforts': [16.0, 18.0]},  # no baseline
        {'grippers.franka_hand.initial_efforts': [-1.0, 20.0]},
    ],
)
def test_malformed_configurations_are_refused(tmp_path: Path, change: dict[str, object]) -> None:
    with pytest.raises(CollectionError):
        load_collection_config(_variant(tmp_path, change))


def test_plan_runs_every_scenario_at_every_grid_value() -> None:
    config = load_collection_config(FILE)
    trials = plan(config, {g: _scenario_ids(g) for g in config.grippers})
    assert len(trials) == config.expected_trials == 600
    assert [t.index for t in trials] == list(range(600))
    for gripper, grid in config.grippers.items():
        own = [t for t in trials if t.gripper == gripper]
        assert len(own) == 300
        counts = Counter((t.scenario_id, t.initial_effort) for t in own)
        assert set(counts.values()) == {1}
        assert Counter(t.initial_effort for t in own) == dict.fromkeys(grid.initial_efforts, 60)
    assert len({t.trial_key for t in trials}) == 600


def test_plan_keeps_scenario_order_and_shuffles_within_a_scenario() -> None:
    config = load_collection_config(FILE)
    ids = _scenario_ids('franka_hand', 3)
    trials = plan(config, {'franka_hand': ids})
    assert [t.scenario_id for t in trials] == [i for i in ids for _ in range(5)]
    orders = {tuple(t.initial_effort for t in trials if t.scenario_id == i) for i in ids}
    assert len(orders) > 1  # shuffled per scenario, not one fixed order


def test_grid_order_is_reproducible_and_seeded() -> None:
    config = load_collection_config(FILE)
    first = grid_order(config, 'robotiq_2f85', 'v2/robotiq_2f85/x/r0/down_5n')
    assert first == grid_order(config, 'robotiq_2f85', 'v2/robotiq_2f85/x/r0/down_5n')
    assert sorted(first) == list(config.grippers['robotiq_2f85'].initial_efforts)
    other = replace(config, order_seed=2027)
    orders = {
        grid_order(other, 'robotiq_2f85', f'v2/robotiq_2f85/{i}/r0/down_5n') for i in range(20)
    }
    reference = {
        grid_order(config, 'robotiq_2f85', f'v2/robotiq_2f85/{i}/r0/down_5n') for i in range(20)
    }
    assert orders != reference


def test_with_initial_effort_changes_only_the_contact_effort() -> None:
    changed = with_initial_effort(ADAPTIVE, 'franka_hand', 16.0)
    before = ADAPTIVE.parameters('franka_hand', 'trajectory')
    after = changed.parameters('franka_hand', 'trajectory')
    assert after.contact_effort.value == 16.0
    assert after.contact_effort.unit == before.contact_effort.unit
    assert replace(after, contact_effort=before.contact_effort) == before
    assert changed.parameters('robotiq_2f85', 'trajectory') == ADAPTIVE.parameters(
        'robotiq_2f85', 'trajectory'
    )
    assert (changed.version, changed.sha256) == (ADAPTIVE.version, ADAPTIVE.sha256)


def test_with_initial_effort_refuses_a_value_outside_the_effort_range() -> None:
    with pytest.raises(CollectionError):
        with_initial_effort(ADAPTIVE, 'robotiq_2f85', 6.0)


def test_record_names_the_configuration() -> None:
    record = load_collection_config(FILE).to_record()
    assert record['schema'] == collection.SCHEMA
    assert record['configuration_sha256'] == ADAPTIVE.sha256


# Simulation-supervised collection (05E C06) -------------------------------


def test_the_simulation_supervised_collection_is_distinct_and_approved() -> None:
    original, supervised = load_collection_config(FILE), load_collection_config(SIM_FILE)
    assert (original.mode, original.status, original.supervision) == (
        collection.AUTONOMOUS,
        'declared',
        None,
    )
    assert (supervised.mode, supervised.status) == (collection.SIM_SUPERVISED, 'approved')
    assert supervised.supervision == collection.SUPERVISION
    assert supervised.approval and 'C06' in supervised.approval['reference']
    assert supervised.sha256 != original.sha256
    # Same grid, policy, scenarios and order as the declared collection.
    same = ('mode', 'status', 'supervision', 'approval', 'sha256', 'source')
    assert replace(supervised, **{k: getattr(original, k) for k in same}) == original


def test_the_simulation_supervised_grid_is_the_approved_600_trials() -> None:
    config = load_collection_config(SIM_FILE)
    assert check(config, ADAPTIVE, BAND) == []
    assert (config.version, config.order_seed, config.repetitions) == ('1.0.0', 2026, (0,))
    assert config.grippers['franka_hand'].initial_efforts == (16.0, 18.0, 20.0, 22.0, 24.0)
    assert config.grippers['robotiq_2f85'].initial_efforts == (2.0, 2.25, 2.5, 2.75, 3.0)
    assert (config.grippers['franka_hand'].unit, config.grippers['robotiq_2f85'].unit) == (
        'N',
        'N*m',
    )
    trials = plan(config, {g: _scenario_ids(g) for g in config.grippers})
    assert len(trials) == config.expected_trials == 600
    for gripper in config.grippers:
        mine = [t for t in trials if t.gripper == gripper]
        assert len(mine) == 300 and len({t.trial_key for t in mine}) == 300
    record = config.to_record()
    assert record['mode'] == collection.SIM_SUPERVISED
    assert record['supervision'] == collection.SUPERVISION


@pytest.mark.parametrize(
    'change',
    [
        {'mode': 'autonomous-physical'},
        {'supervision.criterion_version': 'evaluator-retention/1'},
        {'supervision.label_source': 'hardware'},
        {'supervision': None},
        {'approval': None},  # approved without naming the approval
        {'scenarios.split': 'reserved_evaluation'},
    ],
)
def test_malformed_simulation_supervised_configurations_are_refused(
    tmp_path: Path, change: dict[str, object]
) -> None:
    with pytest.raises(CollectionError):
        load_collection_config(_variant(tmp_path, change, SIM_FILE))


def test_an_autonomous_collection_cannot_carry_supervision(tmp_path: Path) -> None:
    supervision = dict(collection.SUPERVISION)
    with pytest.raises(CollectionError, match='no supervision'):
        load_collection_config(_variant(tmp_path, {'supervision': supervision}))

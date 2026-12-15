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
Selection configuration 2.0.0: separate initial and holding-effort bounds (06B C04).

Tuples are built from the frozen baselines; nothing here claims a tuple
works. Configurations with the holding-effort bound enabled are test
variants of the shipped file, which keeps it disabled.
"""

from __future__ import annotations

import copy
from dataclasses import replace
import hashlib
from pathlib import Path
from typing import Any

from grasping_control.memory.constraints import constrain, CONSTRAINTS_VERSION_2
from grasping_control.memory.eligibility_policy import load_eligibility_policy
from grasping_control.memory.selection_config import (
    load_selection_config,
    parse_selection_config,
    SCHEMA_2,
    SelectionConfig,
    SelectionConfigError,
)
from memory_fixtures import baseline, SELECTION
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
V2_FILE = CONFIG / 'memory_selection_v2.yaml'
V2 = load_selection_config(V2_FILE)
FRANKA, ROBOTIQ = baseline(), baseline('robotiq_2f85')
V1_SHA256 = 'cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe'


def raw() -> dict[str, Any]:
    """Return the shipped 2.0.0 file, parsed, for test variants."""
    return dict(yaml.safe_load(V2_FILE.read_text()))


def with_hold(low: tuple[float, float], high: tuple[float, float]) -> SelectionConfig:
    """Return a test variant of 2.0.0 with the holding-effort bound enabled."""
    data = raw()
    data['constraints']['hold_effort'] = {
        'enabled': True,
        'evidence': 'test fixture',
        'ranges': {
            'franka_hand': {'unit': 'N', 'min': low[0], 'max': high[0]},
            'robotiq_2f85': {'unit': 'N*m', 'min': low[1], 'max': high[1]},
        },
    }
    return parse_selection_config(data)


def test_1_0_0_is_unchanged() -> None:
    raw_1 = (CONFIG / 'memory_selection.yaml').read_bytes()
    assert hashlib.sha256(raw_1).hexdigest() == V1_SHA256
    assert SELECTION.bounds == {} and SELECTION.bounded == ('initial_effort',)


def test_2_0_0_keeps_every_gate_weight_and_selection_rule_of_1_0_0() -> None:
    assert (V2.schema, V2.version, V2.status) == (SCHEMA_2, '2.0.0', 'development')
    assert V2.attributes == SELECTION.attributes and V2.k == SELECTION.k
    assert V2.method == SELECTION.method and V2.distance_scales == SELECTION.distance_scales
    assert V2.conflict_radius == SELECTION.conflict_radius
    for gate in ('min_similarity', 'min_coverage', 'min_confirmed_successes'):
        assert V2.eligibility[gate] == SELECTION.eligibility[gate]
    assert 'initial_effort_band' not in V2.eligibility


def test_2_0_0_bounds_the_efforts_separately_in_native_units() -> None:
    initial, hold = V2.bounds['initial_effort'], V2.bounds['hold_effort']
    assert initial.enabled and V2.bounded == ('initial_effort',)
    assert initial.ranges['franka_hand'].to_dict() == {'unit': 'N', 'min': 16.0, 'max': 24.0}
    assert initial.ranges['robotiq_2f85'].to_dict() == {'unit': 'N*m', 'min': 2.0, 'max': 3.0}
    assert not hold.enabled and hold.ranges == {} and 'no validated' in hold.evidence


def test_the_evidence_quality_policy_pins_both_selection_configurations() -> None:
    policy = load_eligibility_policy(CONFIG / 'memory_eligibility_evidence_quality.yaml')
    policy.check(SELECTION)
    policy.check(V2)


@pytest.mark.parametrize('effort', [16.0, 20.0, 24.0])
def test_an_initial_effort_in_range_is_accepted(effort: float) -> None:
    candidate = replace(FRANKA.parameters, initial_effort=effort)
    result = constrain(candidate, FRANKA, V2)
    assert result.parameters == candidate and result.version == CONSTRAINTS_VERSION_2
    (check,) = [c for c in result.checks if c.name == 'initial_effort']
    assert check.constraint == 'explicit range [16, 24] N'


@pytest.mark.parametrize('effort', [15.0, 25.0])
def test_an_initial_effort_out_of_range_is_rejected_whole(effort: float) -> None:
    result = constrain(replace(FRANKA.parameters, initial_effort=effort), FRANKA, V2)
    assert result.parameters is None and [c.name for c in result.violations] == ['initial_effort']


def test_a_disabled_hold_bound_keeps_the_baseline_hold() -> None:
    candidate = replace(FRANKA.parameters, hold_effort=20.0)
    result = constrain(candidate, FRANKA, V2)
    assert result.parameters is None
    (violation,) = result.violations
    assert violation.name == 'hold_effort' and 'bound disabled' in violation.reason


def test_an_enabled_hold_bound_accepts_a_hold_in_range() -> None:
    config = with_hold((20.0, 2.5), (40.0, 4.5))
    for base, hold in ((FRANKA, 20.0), (FRANKA, 40.0), (ROBOTIQ, 4.5)):
        candidate = replace(base.parameters, hold_effort=hold)
        assert constrain(candidate, base, config).parameters == candidate


def test_initial_and_hold_bounds_are_independent() -> None:
    config = with_hold((25.0, 3.0), (35.0, 4.0))
    # The hold range does not admit an initial effort, nor the reverse.
    in_hold_only = replace(FRANKA.parameters, initial_effort=30.0)
    in_initial_only = replace(FRANKA.parameters, hold_effort=20.0)
    assert [c.name for c in constrain(in_hold_only, FRANKA, config).violations] == [
        'initial_effort'
    ]
    assert [c.name for c in constrain(in_initial_only, FRANKA, config).violations] == [
        'hold_effort'
    ]


def test_a_range_is_limited_by_the_frozen_effort_range() -> None:
    config = with_hold((20.0, 2.5), (60.0, 9.0))
    result = constrain(replace(FRANKA.parameters, hold_effort=45.0), FRANKA, config)
    assert result.parameters is None
    assert result.violations[0].reason == '45 is outside [20, 40]'


def test_a_range_in_another_unit_is_rejected() -> None:
    data = raw()
    data['constraints']['initial_effort']['ranges']['franka_hand']['unit'] = 'N*m'
    config = parse_selection_config(data)
    result = constrain(FRANKA.parameters, FRANKA, config)
    assert result.parameters is None and 'the range is in N*m' in result.violations[0].reason


def _broken(change: str) -> dict[str, Any]:
    data = copy.deepcopy(raw())
    constraints = data['constraints']
    if change == 'band':
        data['eligibility']['initial_effort_band'] = 0.2
    elif change == 'gate':
        data['eligibility']['min_similarity'] = 0.7
    elif change == 'enabled_without_ranges':
        constraints['hold_effort'] = {'enabled': True, 'evidence': 'x'}
    elif change == 'disabled_with_ranges':
        constraints['hold_effort']['ranges'] = constraints['initial_effort']['ranges']
    elif change == 'no_evidence':
        constraints['initial_effort']['evidence'] = ''
    elif change == 'inverted':
        constraints['initial_effort']['ranges']['franka_hand'] = {
            'unit': 'N',
            'min': 24.0,
            'max': 16.0,
        }
    elif change == 'other_parameter':
        constraints['contact_speed'] = {'enabled': False, 'evidence': 'x'}
    elif change == 'missing_hold':
        del constraints['hold_effort']
    elif change == 'status':
        data['status'] = 'provisional'
    return data


@pytest.mark.parametrize(
    'change',
    [
        'band',
        'gate',
        'enabled_without_ranges',
        'disabled_with_ranges',
        'no_evidence',
        'inverted',
        'other_parameter',
        'missing_hold',
        'status',
    ],
)
def test_malformed_2_0_0_files_are_refused(change: str) -> None:
    with pytest.raises(SelectionConfigError):
        parse_selection_config(_broken(change))

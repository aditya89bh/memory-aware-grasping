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
Parameter constraints on a memory recommendation (05A C17).

Tuples are built by the tests from the frozen baselines; nothing here
claims a tuple works.
"""

from __future__ import annotations

from dataclasses import replace

from grasping_control.memory.constraints import constrain
from grasping_control.memory.parameters import RECOMMENDABLE
from grasping_control.memory.selection_config import (
    APPROVED_BOUNDED,
    parse_selection_config,
    SelectionConfigError,
)
from memory_fixtures import baseline, SELECTION
import pytest
from test_memory_medoid import _raw

FRANKA, ROBOTIQ = baseline(), baseline('robotiq_2f85')


def test_only_the_initial_effort_has_an_approved_bound() -> None:
    assert APPROVED_BOUNDED == ('initial_effort',) and SELECTION.bounded == ('initial_effort',)


def test_the_baseline_itself_passes_every_check() -> None:
    for base in (FRANKA, ROBOTIQ):
        result = constrain(base.parameters, base, SELECTION)
        assert not result.violations and result.parameters == base.parameters


@pytest.mark.parametrize('effort', [16.0, 18.5, 20.0, 24.0])
def test_an_initial_effort_within_the_band_is_accepted(effort: float) -> None:
    candidate = replace(FRANKA.parameters, initial_effort=effort)
    result = constrain(candidate, FRANKA, SELECTION)
    assert result.parameters == candidate
    (check,) = [c for c in result.checks if c.name == 'initial_effort']
    assert check.constraint == 'approved bound [16, 24]'


@pytest.mark.parametrize('effort', [15.9, 24.1, 40.0])
def test_an_initial_effort_outside_the_band_is_rejected_not_clipped(effort: float) -> None:
    candidate = replace(FRANKA.parameters, initial_effort=effort)
    result = constrain(candidate, FRANKA, SELECTION)
    assert result.parameters is None
    assert [c.name for c in result.violations] == ['initial_effort']


def test_the_band_is_limited_by_the_effort_range() -> None:
    narrow = replace(FRANKA, effort_min=18.0, effort_max=21.0)
    result = constrain(replace(FRANKA.parameters, initial_effort=22.0), narrow, SELECTION)
    (check,) = result.violations
    assert check.constraint == 'approved bound [18, 21]'


def test_the_robotiq_bound_is_in_newton_metres() -> None:
    inside = replace(ROBOTIQ.parameters, initial_effort=2.95)
    outside = replace(ROBOTIQ.parameters, initial_effort=3.05)
    assert constrain(inside, ROBOTIQ, SELECTION).parameters == inside
    assert constrain(outside, ROBOTIQ, SELECTION).parameters is None


@pytest.mark.parametrize('name', [n for n in RECOMMENDABLE if n != 'initial_effort'])
def test_an_unbounded_parameter_retains_the_baseline(name: str) -> None:
    value = getattr(FRANKA.parameters, name)
    candidate = replace(FRANKA.parameters, **{name: value * 1.05})
    result = constrain(candidate, FRANKA, SELECTION)
    assert result.parameters is None
    (check,) = result.violations
    assert check.name == name and check.constraint == 'baseline retained'
    assert check.reason.startswith('no approved bound')


def test_the_approach_margin_is_not_recommendable() -> None:
    candidate = replace(FRANKA.parameters, approach_until_margin_m=0.02)
    (check,) = constrain(candidate, FRANKA, SELECTION).violations
    assert check.name == 'approach_until_margin_m'
    assert check.reason.startswith('not recommendable')


def test_a_missing_robotiq_margin_matches_its_baseline() -> None:
    assert ROBOTIQ.parameters.approach_until_margin_m is None
    assert not constrain(ROBOTIQ.parameters, ROBOTIQ, SELECTION).violations


def test_other_units_are_rejected() -> None:
    candidate = replace(FRANKA.parameters, effort_unit='N*m')
    (check,) = constrain(candidate, FRANKA, SELECTION).violations
    assert check.name == 'effort_unit'


def test_an_unknown_initial_effort_is_rejected() -> None:
    candidate = replace(FRANKA.parameters, initial_effort=None)
    (check,) = constrain(candidate, FRANKA, SELECTION).violations
    assert check.reason == 'value unknown'


def test_no_candidate_has_no_checks() -> None:
    result = constrain(None, FRANKA, SELECTION)
    assert result.checks == () and result.parameters is None


def test_the_checks_are_recorded() -> None:
    recorded = constrain(FRANKA.parameters, FRANKA, SELECTION).to_dict()
    assert recorded['version'] == 'memory-parameter-constraints/1'
    assert recorded['accepted'] is True
    assert len(recorded['checks']) == 8  # type: ignore[arg-type]


@pytest.mark.parametrize(
    'bounded',
    [
        ['initial_effort', 'hold_effort'],
        ['contact_speed'],
        'initial_effort',
        [1],
        ['initial_effort'] * 2,
    ],
)
def test_an_unapproved_bound_is_refused(bounded: object) -> None:
    data = _raw()
    data['constraints']['bounded'] = bounded
    with pytest.raises(SelectionConfigError):
        parse_selection_config(data)


def test_no_bound_at_all_is_allowed() -> None:
    data = _raw()
    data['constraints']['bounded'] = []
    assert parse_selection_config(data).bounded == ()

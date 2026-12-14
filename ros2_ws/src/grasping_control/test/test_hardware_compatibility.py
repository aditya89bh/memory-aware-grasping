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

"""Hardware compatibility, separate from controller-policy identity (05A C10)."""

from __future__ import annotations

from dataclasses import replace
from typing import Any

from experience_fixtures import adaptive_experience, conventional_record, SIMULATION
from grasping_control.memory.compatibility import (
    check_compatibility,
    CompatibilityError,
    CompatibilityRules,
    HardwareIdentity,
    PolicyIdentity,
)
from grasping_control.memory.conversion import convert
from grasping_control.memory.experience import Experience, ParameterSelection
import pytest

FRANKA = adaptive_experience('franka_hand')
ROBOTIQ = adaptive_experience('robotiq_2f85')
CONVENTIONAL = convert(conventional_record(), SIMULATION)  # franka_hand, calibration 'none'
QUERY = FRANKA.hardware  # an adaptive decision on the Franka hand


def _statuses(experience: Experience, rules: CompatibilityRules | None = None) -> dict[str, str]:
    result = check_compatibility(QUERY, experience, rules)
    return {c.name: c.status for c in result.checks}


def test_the_same_hardware_and_calibration_is_compatible() -> None:
    result = check_compatibility(QUERY, FRANKA)
    assert result.compatible and result.hardware_compatible and result.reasons == ()
    assert set(_statuses(FRANKA).values()) == {'pass'}


def test_another_gripper_is_never_compatible() -> None:
    result = check_compatibility(QUERY, ROBOTIQ)
    assert not result.compatible and not result.hardware_compatible
    statuses = _statuses(ROBOTIQ)
    assert statuses['gripper'] == statuses['effort_units'] == statuses['speed_units'] == 'fail'
    assert any('no cross-gripper transfer' in r for r in result.reasons)
    # Not even with every calibration declared equivalent.
    rules = CompatibilityRules({'sensing-calibration-v1': ('sensing-calibration-v1',)})
    assert not check_compatibility(QUERY, ROBOTIQ, rules).compatible
    assert not check_compatibility(ROBOTIQ.hardware, FRANKA).compatible


def test_a_conventional_trial_on_the_same_hardware_is_compatible() -> None:
    assert CONVENTIONAL.hardware.gripper_id == QUERY.gripper_id
    assert CONVENTIONAL.hardware.sensing_calibration == 'none'
    result = check_compatibility(QUERY, CONVENTIONAL)
    assert result.compatible
    assert _statuses(CONVENTIONAL)['sensing_calibration'] == 'not_applicable'
    assert result.policy == PolicyIdentity('conventional', 'frozen_profile')
    assert check_compatibility(QUERY, FRANKA).policy == PolicyIdentity(
        'adaptive', 'adaptive_frozen'
    )


@pytest.mark.parametrize(
    ('change', 'check'),
    [
        ({'backend_id': 'mujoco_position'}, 'backend'),
        ({'effort_unit': 'kN'}, 'effort_units'),
        ({'effort_quantity': 'grip_force_command'}, 'effort_units'),
        ({'speed_unit': 'mm/s'}, 'speed_units'),
        ({'speed_quantity': 'joint_velocity'}, 'speed_units'),
        ({'sensing_calibration': 'sensing-calibration-v0'}, 'sensing_calibration'),
    ],
)
def test_each_hardware_difference_is_incompatible(change: dict[str, str], check: str) -> None:
    other = replace(FRANKA, hardware=replace(FRANKA.hardware, **change))
    result = check_compatibility(QUERY, other)
    assert not result.compatible and not result.hardware_compatible
    assert [c.name for c in result.checks if c.status == 'fail'] == [check]


def test_a_declared_equivalent_calibration_is_compatible() -> None:
    older = replace(FRANKA, hardware=replace(FRANKA.hardware, sensing_calibration='cal-a'))
    rules = CompatibilityRules({'sensing-calibration-v1': ('cal-a',)})
    assert check_compatibility(QUERY, older, rules).compatible
    assert not check_compatibility(QUERY, older).compatible  # not by default


def test_a_superseded_calibration_is_rejected_for_every_policy() -> None:
    rules = CompatibilityRules(superseded_calibrations=('sensing-calibration-v1', 'none'))
    assert _statuses(FRANKA, rules)['sensing_calibration'] == 'fail'
    assert _statuses(CONVENTIONAL, rules)['sensing_calibration'] == 'fail'


def test_policy_acceptance_is_separate_from_hardware() -> None:
    rules = CompatibilityRules(accepted_policies=('adaptive', 'memory_aware'))
    result = check_compatibility(QUERY, CONVENTIONAL, rules)
    assert not result.compatible and result.hardware_compatible
    assert [c.name for c in result.checks if c.status == 'fail'] == ['policy']


def test_a_memory_aware_trial_is_judged_by_its_hardware() -> None:
    memory = replace(
        FRANKA,
        parameter_selection=ParameterSelection('memory', 'decision-1'),
        execution=replace(FRANKA.execution, policy='memory_aware'),
    )
    result = check_compatibility(QUERY, memory)
    assert result.compatible
    assert result.policy == PolicyIdentity('memory_aware', 'memory')


def test_the_identity_and_checks_are_recorded() -> None:
    record: Any = check_compatibility(QUERY, ROBOTIQ).to_dict()
    assert record['compatible'] is False
    assert record['hardware'] == HardwareIdentity.of(ROBOTIQ.hardware).to_dict()
    assert record['policy'] == {'policy': 'adaptive', 'parameter_source': 'adaptive_frozen'}
    assert {c['name'] for c in record['checks']} == {
        'gripper',
        'backend',
        'effort_units',
        'speed_units',
        'sensing_calibration',
        'schema',
        'policy',
    }
    assert CompatibilityRules().to_dict()['version'] == 'hardware-compatibility/1'


@pytest.mark.parametrize(
    'kwargs',
    [
        {'accepted_policies': ('learned',)},
        {'accepted_policies': ()},
        {'equivalent_calibrations': {'a': ('b',)}, 'superseded_calibrations': ('b',)},
    ],
)
def test_malformed_rules_are_refused(kwargs: dict[str, object]) -> None:
    with pytest.raises(CompatibilityError):
        CompatibilityRules(**kwargs)  # type: ignore[arg-type]

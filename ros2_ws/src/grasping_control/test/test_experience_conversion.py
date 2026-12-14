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

"""Conversion of application trial records into experiences (04C C27)."""

from __future__ import annotations

import re

from experience_fixtures import adaptive_record, conventional_record, SIMULATION
from grasping_control.memory.conversion import (
    ConversionError,
    convert,
    PrivilegedDataError,
    source_sha256,
    trial_ref,
)
from grasping_control.memory.evidence import OutcomeLabel, Reliability
import pytest
from test_adaptive_controller import HOLD

# Scenario and evaluator words: object names, mass, friction, loads, the
# evaluator's labels and the harness's metadata.
LEAKS = (
    'cyl_s040',
    'm0250',
    'f050',
    'down_10n',
    'v2-',
    'evaluator',
    'displacement',
    'lost_during',
    'excessive',
    'benchmark',
    'harness',
    'scenario',
)


@pytest.mark.parametrize('make', [adaptive_record, conventional_record])
def test_no_evaluator_or_scenario_information_reaches_an_experience(make: object) -> None:
    record = make()  # type: ignore[operator]
    assert 'cyl_s040' in record['trial_id']  # the harness named the trial after a scenario
    text = _without_digests(convert(record, SIMULATION).canonical_json())
    for word in LEAKS:
        assert word not in text, word


# Content hashes (source_sha256, experience and trial ids) are lowercase hex
# derived from wall-clock times, so about one record in 600 contains a
# scenario word such as 'f050' by chance. They carry no scenario
# information: mask them before searching, and only them.
_DIGEST = re.compile(r'(?<![0-9a-z])(?:[a-z]+-)?[0-9a-f]{24,}(?![0-9a-z])')


def _without_digests(text: str) -> str:
    return _DIGEST.sub('<digest>', text)


def test_masking_digests_cannot_hide_a_scenario_name() -> None:
    assert _without_digests('"trial-b993db11ff050fc84ad469ed"') == '"<digest>"'
    assert _without_digests('"c72636f05078440a16c5f5ae73cafe00"') == '"<digest>"'
    for name in ('cyl_s040_m0250_f050_down_10n', 'f050', 'v2-cyl_s040', 'trial-cyl_s040'):
        assert _without_digests(f'"{name}"') == f'"{name}"'


def test_an_experience_is_traceable_to_its_source_record() -> None:
    record = adaptive_record()
    experience = convert(record)
    assert experience.provenance['source_sha256'] == source_sha256(record)
    assert experience.provenance['source_schema'] == record['schema']
    started = record['started']
    assert experience.trial_ref == trial_ref(
        record['trial_id'], started['wall'], started['monotonic']
    )
    assert convert(record) == experience  # deterministic: same record, same experience


def test_two_policies_on_the_same_trial_id_are_two_experiences() -> None:
    adaptive, conventional = convert(adaptive_record()), convert(conventional_record())
    assert adaptive.trial_ref != conventional.trial_ref
    assert adaptive.experience_id != conventional.experience_id


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
def test_adaptive_parameters_and_actions_are_kept(gripper: str) -> None:
    contact, hold, step = HOLD[gripper]
    record = adaptive_record(gripper)
    experience = convert(record)
    assert experience.initial_parameters.effort == contact
    assert experience.final_parameters.effort == hold
    actions = experience.adaptive_actions
    assert [(a.from_value, a.to_value, a.status) for a in actions] == [
        (contact, contact + step, 'applied'),
        (contact + step, hold, 'applied'),
    ]
    assert all(a.reason and a.stamp is not None for a in actions)
    assert experience.observations.contact_detected is True
    assert experience.execution.policy == 'adaptive'
    assert experience.execution.termination == 'window_elapsed'
    hardware = experience.hardware
    assert hardware.gripper_id == gripper
    assert hardware.effort_unit == ('N' if gripper == 'franka_hand' else 'N*m')


def test_a_conventional_trial_has_no_actions_and_assessed_nothing() -> None:
    experience = convert(conventional_record())
    assert experience.adaptive_actions == ()
    assert experience.initial_parameters == experience.final_parameters
    observations = experience.observations
    assert (observations.contact_detected, observations.settled, observations.loss_indicated) == (
        None,
        None,
        None,
    )


def test_the_unknown_outcome_is_preserved() -> None:
    record = adaptive_record()
    assert record['outcome']['label'] == 'unknown'
    outcome = convert(record).outcome
    assert outcome.label is OutcomeLabel.UNKNOWN
    assert outcome.reliability is Reliability.INDIRECT
    assert outcome.reason == record['outcome']['reason']


def test_an_unsupported_success_is_refused_not_stored() -> None:
    record = adaptive_record()
    record['outcome']['label'] = 'success'  # indirect evidence only
    with pytest.raises(ConversionError, match='direct'):
        convert(record)


def test_evaluator_evidence_in_a_record_is_refused() -> None:
    record = adaptive_record()
    record['evidence'].append(
        {**record['evidence'][0], 'source': 'evaluator', 'evidence_type': 'object_retention'}
    )
    with pytest.raises(PrivilegedDataError):
        convert(record)


def test_undeclared_environment_values_are_refused() -> None:
    from grasping_control.memory.context import ContextSource, ContextValue

    with pytest.raises(ConversionError, match='declared'):
        convert(
            adaptive_record(),
            {'measured_load_n': ContextValue(ContextSource.MEASURED, 10.0, 'N')},
        )


@pytest.mark.parametrize('field', ['commands', 'policy', 'started', 'evidence', 'provenance'])
def test_an_incomplete_record_is_refused(field: str) -> None:
    record = adaptive_record()
    del record[field]
    with pytest.raises(ConversionError):
        convert(record)


def test_an_unknown_record_schema_is_refused() -> None:
    record = adaptive_record()
    record['schema'] = 'conventional-grasp-record/1'
    with pytest.raises(ConversionError, match='schema'):
        convert(record)


def test_a_trial_without_a_grasp_is_not_an_experience() -> None:
    record = adaptive_record()
    record['commands'] = [c for c in record['commands'] if c['operation'] != 'grasp']
    with pytest.raises(ConversionError, match='no resolved grasp'):
        convert(record)

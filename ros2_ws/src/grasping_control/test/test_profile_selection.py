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
"""Deterministic profile selection from the declared task context."""

from dataclasses import replace
from pathlib import Path

from grasping_control.application.profiles import load_profiles
from grasping_control.application.selection import (
    ProfileSelectionError,
    select_profile,
    TaskContext,
)
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
PROFILES = load_profiles(CATALOG, CONFIG / 'conventional_profiles.yaml', CONFIG)


@pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])
@pytest.mark.parametrize('category', ['small', 'medium', 'large', 'default'])
def test_a_declared_category_selects_its_profile(gripper: str, category: str) -> None:
    selection = select_profile(PROFILES, gripper, 'trajectory', TaskContext('t1', category))
    assert selection.profile.profile_id == f'{gripper}/trajectory/{category}'
    assert not selection.fallback and selection.requested_category == category
    record = selection.to_record()
    assert (
        record['profile_version'] == PROFILES.version
        and record['profiles_sha256'] == PROFILES.sha256
    )


@pytest.mark.parametrize('category', [None, 'cylinder_d50', 'glass'])
def test_undeclared_or_unknown_categories_use_the_fallback(category: str | None) -> None:
    selection = select_profile(PROFILES, 'franka_hand', 'trajectory', TaskContext('t', category))
    assert selection.fallback and selection.profile.category == 'default'
    assert 'fallback' in selection.reason


def test_selection_is_deterministic() -> None:
    context = TaskContext('t', 'small')
    first = select_profile(PROFILES, 'robotiq_2f85', 'trajectory', context)
    for _ in range(20):
        assert select_profile(PROFILES, 'robotiq_2f85', 'trajectory', context) == first


def test_unsupported_configurations_are_rejected() -> None:
    with pytest.raises(ProfileSelectionError, match='no conventional profile for franka'):
        select_profile(PROFILES, 'franka_hand', 'parallel_gripper', TaskContext('t'))
    with pytest.raises(ProfileSelectionError, match='no conventional profile for other'):
        select_profile(PROFILES, 'other', 'trajectory', TaskContext('t'))
    strict = replace(PROFILES, fallback_category=None)
    with pytest.raises(ProfileSelectionError, match='no fallback category'):
        select_profile(strict, 'franka_hand', 'trajectory', TaskContext('t', 'glass'))
    assert select_profile(strict, 'franka_hand', 'trajectory', TaskContext('t', 'small'))


def test_hidden_properties_cannot_be_declared() -> None:
    context = TaskContext.from_mapping({'trial_id': 't9', 'object_category': 'medium'})
    assert context.to_record() == {
        'trial_id': 't9',
        'object_category': 'medium',
        'release_after': False,
        'notes': '',
    }
    for hidden in ('object_pose', 'mass', 'friction', 'object_name'):
        with pytest.raises(ValueError, match='undeclared task inputs'):
            TaskContext.from_mapping({'trial_id': 't', hidden: 1})
    with pytest.raises(ValueError, match='trial_id'):
        TaskContext.from_mapping({'object_category': 'small'})
    with pytest.raises(ValueError, match='release_after'):
        TaskContext.from_mapping({'trial_id': 't', 'release_after': 'yes'})

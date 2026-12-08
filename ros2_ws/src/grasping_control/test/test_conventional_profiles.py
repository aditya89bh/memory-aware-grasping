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
"""Conventional grasp profiles: the shipped file, its tuning provenance and its checks."""

import copy
import json
from pathlib import Path

from grasping_control.application.profiles import (
    GraspProfile,
    load_profiles,
    parse_profiles,
    ProfileError,
    SCHEMA,
)
from grasping_control.application.records import Operation
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
FILE = CONFIG / 'conventional_profiles.yaml'
TUNING = Path(__file__).resolve().parents[4] / 'results' / 'conventional_baseline_tuning'
DATA = yaml.safe_load(FILE.read_text())


def _parse(data: object) -> object:
    return parse_profiles(data, CATALOG, CONFIG)


def test_the_file_loads_with_provenance() -> None:
    profiles = load_profiles(CATALOG, FILE, CONFIG)
    assert (profiles.schema, profiles.version, profiles.status) == (SCHEMA, '0.3.0', 'frozen')
    assert len(profiles.sha256) == 64 and profiles.source == str(FILE)
    assert profiles.fallback_category == 'default'
    assert set(profiles.categories) == {'small', 'medium', 'large', 'default'}
    assert len(profiles.profiles) == 8
    assert {backend for _, backend, _ in profiles.profiles} == {'trajectory'}
    for profile in profiles.profiles.values():
        assert profile.retries.physical == 0 and profile.version == '0.3.0'
        assert profile.recovery == 'report_unresolved'


def _tuned(gripper: str) -> dict[str, object]:
    result: dict[str, object] = json.loads(
        (TUNING / f'{gripper}_development.json').read_text(encoding='utf-8')
    )
    return result


UNITS = {'franka_hand': ('m/s', 'N'), 'robotiq_2f85': ('rad/s', 'N*m')}


@pytest.mark.parametrize('gripper', sorted(UNITS))
def test_the_profiles_are_the_development_selection(gripper: str) -> None:
    result = _tuned(gripper)
    assert result['split'] == 'development' and result['preliminary'] is True
    assert result['objects'] == ['cylinder_d30', 'cylinder_d70']  # never held-out objects
    assert not result['uncommitted_changes']
    selection = result['selection']
    assert isinstance(selection, dict)
    speed_unit, effort_unit = UNITS[gripper]
    for (name, _, _), profile in load_profiles(CATALOG, FILE, CONFIG).profiles.items():
        if name != gripper:
            continue
        assert profile.speed is not None and profile.effort is not None
        assert (profile.speed.value, profile.speed.unit) == (selection['speed'], speed_unit)
        assert (profile.effort.value, profile.effort.unit) == (selection['effort'], effort_unit)


@pytest.mark.parametrize('gripper', sorted(UNITS))
def test_the_selection_retains_every_development_trial_with_a_margin(gripper: str) -> None:
    result = _tuned(gripper)
    selection = result['selection']
    assert isinstance(selection, dict) and isinstance(result['summaries'], list)
    (chosen,) = [
        s
        for s in result['summaries']
        if (s['speed'], s['effort']) == (selection['speed'], selection['effort'])
    ]
    assert chosen['retention_rate'] == 1.0 and chosen['repeatable']
    # The one-step margin: the next lower effort retains everything too.
    same_speed = [s for s in result['summaries'] if s['speed'] == selection['speed']]
    lower = max((s for s in same_speed if s['effort'] < selection['effort']), key=_effort)
    assert lower['retention_rate'] == 1.0


@pytest.mark.parametrize('gripper', sorted(UNITS))
def test_held_out_results_ran_the_frozen_file_only(gripper: str) -> None:
    held_out = json.loads((TUNING / f'{gripper}_held_out.json').read_text(encoding='utf-8'))
    profiles = load_profiles(CATALOG, FILE, CONFIG)
    # Rerun the held-out trials whenever the profile file changes.
    assert held_out['profiles']['sha256'] == profiles.sha256
    assert held_out['profiles']['status'] == 'frozen' and not held_out['uncommitted_changes']
    assert 'selection' not in held_out and 'seed' not in held_out
    development = _tuned(gripper)['objects']
    assert isinstance(development, list)
    assert not set(held_out['objects']) & set(development)
    for trial in held_out['trials']:
        profile = profiles.profiles[gripper, 'trajectory', trial['profile'].split('/')[-1]]
        assert profile.speed is not None and profile.effort is not None
        assert (trial['speed'], trial['effort']) == (profile.speed.value, profile.effort.value)


def _effort(summary: dict[str, float]) -> float:
    return summary['effort']


def test_efforts_stay_in_each_grippers_own_quantity() -> None:
    profiles = load_profiles(CATALOG, FILE, CONFIG).profiles
    franka = profiles['franka_hand', 'trajectory', 'default']
    robotiq = profiles['robotiq_2f85', 'trajectory', 'default']
    assert franka.effort is not None and robotiq.effort is not None
    assert (franka.effort.unit, robotiq.effort.unit) == ('N', 'N*m')
    assert not robotiq.effort.comparable_to(franka.effort)


def test_profile_commands_carry_the_profile() -> None:
    profile = load_profiles(CATALOG, FILE, CONFIG).profiles['franka_hand', 'trajectory', 'small']
    assert (
        isinstance(profile, GraspProfile) and profile.profile_id == 'franka_hand/trajectory/small'
    )
    grasp = profile.command(Operation.GRASP, 'c1')
    assert (grasp.aperture_m, grasp.timeout_s, grasp.profile_id) == (0.0, 5.0, profile.profile_id)
    assert profile.command(Operation.OPEN, 'c2').aperture_m == 0.06
    with pytest.raises(ProfileError):
        profile.command(Operation.MOVE, 'c3')


def _edited(**changes: object) -> dict[str, object]:
    data: dict[str, object] = copy.deepcopy(DATA)
    profiles = data['profiles']
    assert isinstance(profiles, list)
    profiles[0].update(changes)
    return data


@pytest.mark.parametrize(
    'changes, message',
    [
        ({'retries': {'physical': 1, 'transient': 1}}, 'physical retries must be 0'),
        ({'retries': {'physical': 0, 'transient': -1}}, 'transient retries'),
        ({'recovery': 'release'}, 'recovery must be one of'),
        ({'observation_window_s': 0.0}, 'observation_window_s must be positive'),
        ({'open_aperture_m': 0.2}, 'open cannot be executed'),
        ({'command_deadline_s': 30.0}, 'cannot be executed'),
        (
            {'speed': {'value': 1.0, 'unit': 'rad/s', 'quantity': 'driver_reference_speed'}},
            'cannot be executed',
        ),
        ({'effort': {'value': 20.0, 'unit': 'N*m', 'quantity': 'driver_torque_limit'}}, 'cannot'),
        ({'effort': {'value': 20.0, 'unit': 'N'}}, 'needs value, unit and quantity'),
        ({'category': 'tiny'}, 'unknown category'),
        ({'backend': 'parallel_gripper'}, 'cannot be executed'),
        ({'gripper': 'unknown_gripper'}, 'unknown_gripper'),
        ({'open_aperture_m': float('nan')}, 'finite number'),
    ],
)
def test_invalid_profiles_are_rejected(changes: dict[str, object], message: str) -> None:
    with pytest.raises(ProfileError, match=message):
        _parse(_edited(**changes))


def test_invalid_files_are_rejected() -> None:
    for key, value, message in (
        ('schema', 'other/1', 'schema must be'),
        ('version', '', 'version is required'),
        ('status', 'tuned', 'status must be one of'),
        ('fallback_category', 'none', 'is not a category'),
        ('profiles', [], 'non-empty list'),
    ):
        data = copy.deepcopy(DATA)
        data[key] = value
        with pytest.raises(ProfileError, match=message):
            _parse(data)
    duplicated = copy.deepcopy(DATA)
    duplicated['profiles'].append(copy.deepcopy(duplicated['profiles'][0]))
    with pytest.raises(ProfileError, match='defined twice'):
        _parse(duplicated)
    no_fallback = copy.deepcopy(DATA)
    no_fallback['profiles'] = [p for p in no_fallback['profiles'] if p['category'] != 'default']
    with pytest.raises(ProfileError, match=r"no 'default' fallback profile"):
        _parse(no_fallback)
    extra = _edited(colour='red')
    with pytest.raises(ProfileError, match=r"unknown \['colour'\]"):
        _parse(extra)

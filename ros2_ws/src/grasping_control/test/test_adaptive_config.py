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
"""The versioned adaptive controller configuration (04B C13)."""

import copy
from dataclasses import replace
from pathlib import Path

from grasping_control.application.adaptive_config import (
    AdaptiveConfigError,
    INTERVAL_APPLIED,
    INTERVAL_SENT,
    load_adaptive_config,
    parse_adaptive_config,
)
from grasping_control.application.profiles import load_profiles
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
FILE = CONFIG / 'adaptive_controllers_seed.yaml'
FROZEN = CONFIG / 'adaptive_controllers.yaml'
INTERVAL = CONFIG / 'adaptive_controllers_interval.yaml'
DATA = yaml.safe_load(FILE.read_text())
GRIPPERS = ['franka_hand', 'robotiq_2f85']


def _parse(change: dict[str, object], index: int = 0) -> None:
    data = copy.deepcopy(DATA)
    for key, value in change.items():
        target = data['controllers'][index]
        *path, last = key.split('.')
        for part in path:
            target = target[part]
        target[last] = value
    parse_adaptive_config(data, CATALOG, CONFIG)


def test_the_file_loads_with_its_provenance() -> None:
    config = load_adaptive_config(CATALOG, FILE, CONFIG)
    assert (config.schema, config.version, config.status) == (
        'adaptive-grasp-config/1',
        '0.1.0',
        'seed',
    )
    assert len(config.sha256) == 64 and config.source == str(FILE)
    assert set(config.controllers) == {(g, 'trajectory') for g in GRIPPERS}


@pytest.mark.parametrize(
    ('gripper', 'hold', 'contact_speed', 'margin'),
    [('franka_hand', 30.0, 0.05, 0.01), ('robotiq_2f85', 3.5, 1.5, None)],
)
def test_the_frozen_file_holds_the_tuning_selection(
    gripper: str, hold: float, contact_speed: float, margin: float | None
) -> None:
    config = load_adaptive_config(CATALOG, FROZEN, CONFIG)
    assert (config.version, config.status) == ('1.0.0', 'frozen')
    seed = load_adaptive_config(CATALOG, FILE, CONFIG).parameters(gripper, 'trajectory')
    parameters = config.parameters(gripper, 'trajectory')
    assert parameters.hold_effort.value == hold
    assert parameters.contact_speed.value == contact_speed
    assert parameters.approach_until_margin_m == margin
    # Initial parameters stay the frozen conventional profile's.
    assert parameters.contact_effort == seed.contact_effort
    assert parameters.approach_speed == seed.approach_speed
    for category in ('default', 'small', 'medium', 'large'):
        assert parameters.open_aperture(category) == seed.open_aperture(category)


@pytest.mark.parametrize('gripper', GRIPPERS)
def test_the_seed_starts_from_the_frozen_conventional_profile(gripper: str) -> None:
    profiles = load_profiles(CATALOG, CONFIG / 'conventional_profiles.yaml', CONFIG)
    parameters = load_adaptive_config(CATALOG, FILE, CONFIG).parameters(gripper, 'trajectory')
    for category in ('default', 'small', 'medium', 'large'):
        profile = profiles.profiles[gripper, 'trajectory', category]
        assert parameters.open_aperture(category) == profile.open_aperture_m
        assert parameters.contact_speed == parameters.approach_speed == profile.speed
        assert parameters.contact_effort == parameters.hold_effort == profile.effort
        assert parameters.close_target_aperture_m == profile.close_target_aperture_m
        assert parameters.window_s == profile.observation_window_s
    # Seed: no free-motion speed change, no effort rule (hold = contact).
    assert parameters.approach_until_margin_m is None
    assert parameters.open_aperture(None) == parameters.open_aperture('unknown')


@pytest.mark.parametrize(
    ('change', 'message'),
    [
        ({'hold.effort.value': 45.0}, 'hold_effort 45.0 is outside'),
        ({'effort_range': {'min': 10.0, 'max': 500.0}}, 'cannot be executed'),
        ({'effort_range': {'min': 30.0, 'max': 20.0}}, 'min must be below max'),
        ({'max_step': 31.0}, 'max_step exceeds'),
        ({'hold.effort.unit': 'N*m'}, r'is in N, not N\*m'),
        ({'recovery': 'release'}, 'recovery must be'),
        ({'observation.period_s': 0.005}, 'rate_hz must be within'),
        ({'contact_detection.velocity_drop_fraction': 1.5}, 'velocity_drop_fraction'),
        ({'max_adjustments': -1}, 'max_adjustments'),
        ({'approach.until_margin_m': 0.01, 'approach.speed.value': 0.2}, 'cannot be executed'),
        ({'open_aperture_m': {'small': 0.06}}, "needs a 'default'"),
        ({'surprise': 1}, 'unknown'),
    ],
)
def test_invalid_configurations_are_rejected(change: dict[str, object], message: str) -> None:
    with pytest.raises(AdaptiveConfigError, match=message):
        _parse(change)


@pytest.mark.parametrize('index', [0, 1])
@pytest.mark.parametrize('margin', [0.01, 0.2])
def test_only_planned_approaches_are_checked(index: int, margin: float) -> None:
    # Franka large: 0.075 + 0.01 m reaches the 0.08 m opening, so the
    # controller closes once at contact speed and no approach is checked.
    _parse({'approach.until_margin_m': margin}, index=index)


def test_a_robotiq_effort_is_never_a_franka_effort() -> None:
    with pytest.raises(AdaptiveConfigError, match='cannot be executed'):
        franka = {'value': 2.5, 'unit': 'N', 'quantity': 'actuator_tendon_force_limit'}
        _parse({'contact.effort': franka, 'hold.effort': franka}, index=1)


# -- schema 2: what min_interval_s is timed from (06B follow-up) ----------------


def test_schema_1_files_time_the_interval_from_the_request() -> None:
    for path in (FILE, FROZEN):
        config = load_adaptive_config(CATALOG, path, CONFIG)
        assert all(p.interval_from == INTERVAL_SENT for p in config.controllers.values())


def test_the_interval_file_is_the_frozen_one_but_for_the_interval_basis() -> None:
    frozen = load_adaptive_config(CATALOG, FROZEN, CONFIG)
    revised = load_adaptive_config(CATALOG, INTERVAL, CONFIG)
    assert (revised.schema, revised.version, revised.status) == (
        'adaptive-grasp-config/2',
        '1.1.0',
        'frozen',
    )
    assert (frozen.version, frozen.schema) == ('1.0.0', 'adaptive-grasp-config/1')
    assert revised.controllers.keys() == frozen.controllers.keys()
    for key, parameters in revised.controllers.items():
        assert parameters.interval_from == INTERVAL_APPLIED
        assert replace(parameters, interval_from=INTERVAL_SENT) == frozen.controllers[key]
    assert (revised.sensing_calibration, revised.base_profiles, revised.category_widths_m) == (
        frozen.sensing_calibration,
        frozen.base_profiles,
        frozen.category_widths_m,
    )


def _interval_data() -> dict[str, object]:
    return yaml.safe_load(INTERVAL.read_text())  # type: ignore[no-any-return]


@pytest.mark.parametrize(
    ('schema', 'value', 'message'),
    [
        ('adaptive-grasp-config/1', INTERVAL_APPLIED, 'unknown'),  # schema 1 cannot state it
        ('adaptive-grasp-config/2', None, 'missing'),  # schema 2 must
        ('adaptive-grasp-config/2', 'answered', 'adjustment_interval_from must be'),
        ('adaptive-grasp-config/3', INTERVAL_APPLIED, 'schema must be'),
    ],
)
def test_the_interval_basis_is_declared_by_schema(
    schema: str, value: str | None, message: str
) -> None:
    data = _interval_data()
    data['schema'] = schema
    for entry in data['controllers']:  # type: ignore[attr-defined]
        if value is None:
            del entry['adjustment_interval_from']
        else:
            entry['adjustment_interval_from'] = value
    with pytest.raises(AdaptiveConfigError, match=message):
        parse_adaptive_config(data, CATALOG, CONFIG)

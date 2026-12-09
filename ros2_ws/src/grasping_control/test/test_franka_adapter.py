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
"""The Franka hand adapter (translation only; no ROS 2 graph)."""

import math
from pathlib import Path

from grasping_control.adapters.common import (
    AdapterError,
    JointSample,
    NativeCommand,
    Reading,
    ReadingStatus,
)
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.gateway_client import goal_for
from grasping_control.capabilities import CapabilityCatalog, load_capabilities
from grasping_control.limits import load_limits
from grasping_control.units import UnitError
import pytest
from sensor_msgs.msg import JointState

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(scope='module')
def catalog() -> CapabilityCatalog:
    return load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))


def test_the_adapter_is_bound_to_a_franka_profile(catalog: CapabilityCatalog) -> None:
    adapter = FrankaHandAdapter.from_catalog(catalog, 'trajectory')
    assert adapter.joint == 'finger_joint1'
    assert adapter.backend == 'trajectory'
    assert adapter.capabilities is catalog.get('franka_hand', 'trajectory')
    with pytest.raises(AdapterError, match='needs a franka_hand profile'):
        FrankaHandAdapter(catalog.get('robotiq_2f85', 'trajectory'))


def test_native_commands_become_gateway_goals() -> None:
    goal = goal_for(NativeCommand('finger_joint1', 0.02, 0.05, 20.0))
    assert list(goal.command.name) == ['finger_joint1']
    assert list(goal.command.position) == [0.02]
    assert list(goal.command.velocity) == [0.05]
    assert list(goal.command.effort) == [20.0]
    # Omitted inputs are omitted, not zero: the gateway applies its defaults.
    bare = goal_for(NativeCommand('finger_joint1', 0.02))
    assert list(bare.command.velocity) == []
    assert list(bare.command.effort) == []


@pytest.fixture
def adapter(catalog: CapabilityCatalog) -> FrankaHandAdapter:
    return FrankaHandAdapter(catalog.get('franka_hand', 'trajectory'))


def test_aperture_is_twice_the_finger_position(adapter: FrankaHandAdapter) -> None:
    command = adapter.command(0.05)
    assert command.joint == 'finger_joint1'
    assert command.position == pytest.approx(0.025)
    assert (command.speed, command.effort) == (None, None)
    assert adapter.command(0.08).position == pytest.approx(0.04)
    assert adapter.command(0.0).position == 0.0
    assert adapter.aperture_of(command) == pytest.approx(0.05)


def test_aperture_speed_is_twice_the_finger_speed(adapter: FrankaHandAdapter) -> None:
    command = adapter.command(0.05, aperture_speed=0.1)
    assert command.speed == pytest.approx(0.05)
    assert adapter.aperture_speed_of(command) == pytest.approx(0.1)
    assert adapter.aperture_speed_of(adapter.command(0.05)) is None


def test_actuator_effort_is_passed_unchanged(adapter: FrankaHandAdapter) -> None:
    # An actuator force limit in N, not a grasp force: no conversion.
    assert adapter.command(0.05, actuator_effort=20.0).effort == 20.0
    assert adapter.command(0.05).effort is None


def test_native_commands_are_not_converted(adapter: FrankaHandAdapter) -> None:
    assert adapter.native(0.02, 0.05, 30.0) == NativeCommand('finger_joint1', 0.02, 0.05, 30.0)


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_non_finite_inputs_are_refused(adapter: FrankaHandAdapter, bad: float) -> None:
    with pytest.raises(UnitError):
        adapter.command(bad)
    with pytest.raises(UnitError):
        adapter.command(0.05, aperture_speed=bad)
    with pytest.raises(UnitError):
        adapter.command(0.05, actuator_effort=bad)
    with pytest.raises(UnitError):
        adapter.native(bad)


NAN = math.nan
JOINTS = ('finger_joint1', 'finger_joint2')


def _sample(
    stamp: float = 10.0,
    positions: tuple[float, ...] = (0.01, 0.012),
    names: tuple[str, ...] = JOINTS,
    velocities: tuple[float, ...] = (NAN, NAN),
    efforts: tuple[float, ...] = (NAN, NAN),
) -> JointSample:
    return JointSample(stamp, names, positions, velocities, efforts)


def test_fresh_joint_states_are_measured(adapter: FrankaHandAdapter) -> None:
    observation = adapter.observe(_sample(), now=10.2)
    assert observation.gripper_id == 'franka_hand'
    assert observation.stamp == 10.0
    assert observation.age == pytest.approx(0.2)
    assert observation['position'] == Reading(ReadingStatus.MEASURED, 'm', 0.01)
    aperture = observation['aperture']
    assert aperture.status is ReadingStatus.MEASURED
    assert aperture.value == pytest.approx(0.022)  # both fingers, not twice the first
    assert set(observation.readings) == set(adapter.capabilities.quantities)


@pytest.mark.parametrize('placeholder', [NAN, 0.0])
def test_placeholders_are_never_measurements(
    adapter: FrankaHandAdapter, placeholder: float
) -> None:
    sample = _sample(velocities=(placeholder,) * 2, efforts=(placeholder,) * 2)
    observation = adapter.observe(sample, now=10.0)
    for quantity in ('speed', 'aperture_speed', 'effort', 'grasp_force', 'object_pose'):
        reading = observation[quantity]
        assert reading.status is ReadingStatus.UNAVAILABLE, quantity
        assert reading.value is None, quantity
        assert 'ground truth' in reading.reason, quantity
    for quantity in ('motor_current', 'object_detected'):
        assert observation[quantity].status is ReadingStatus.UNAVAILABLE
        assert observation[quantity].reason == 'not provided by the simulated gripper'


def test_old_joint_states_are_stale(adapter: FrankaHandAdapter) -> None:
    observation = adapter.observe(_sample(stamp=10.0), now=11.5)
    for quantity in ('position', 'aperture'):
        reading = observation[quantity]
        assert reading.status is ReadingStatus.STALE
        assert not reading.current
        assert '1.500 s old' in reading.reason
    assert observation['aperture'].value == pytest.approx(0.022)  # the last value, flagged


def test_no_joint_state_is_missing(adapter: FrankaHandAdapter) -> None:
    observation = adapter.observe(None, now=10.0)
    assert (observation.stamp, observation.age) == (None, None)
    for quantity in ('position', 'aperture'):
        assert observation[quantity] == Reading(
            ReadingStatus.MISSING, 'm', reason='no joint state received'
        )


def test_a_missing_finger_leaves_the_aperture_unknown(adapter: FrankaHandAdapter) -> None:
    sample = _sample(names=('finger_joint1',), positions=(0.01,))
    observation = adapter.observe(sample, now=10.0)
    assert observation['position'].status is ReadingStatus.MEASURED
    assert observation['aperture'].status is ReadingStatus.MISSING
    assert 'finger_joint2' in observation['aperture'].reason


def test_a_clock_lagging_by_a_few_steps_is_tolerated(adapter: FrankaHandAdapter) -> None:
    observation = adapter.observe(_sample(stamp=10.002), now=10.0)  # /clock one step behind
    assert observation['position'].status is ReadingStatus.MEASURED
    assert observation.age == 0.0


@pytest.mark.parametrize(
    'sample, now, reason',
    [
        (_sample(positions=(NAN, 0.01)), 10.0, 'finger_joint1 position is nan'),
        (_sample(stamp=10.5), 10.0, 'stamped 0.500 s ahead'),
        (_sample(stamp=10.011), 10.0, 'stamped 0.011 s ahead'),
        (_sample(stamp=math.inf), 10.0, 'not finite'),
    ],
)
def test_unusable_joint_states_are_invalid(
    adapter: FrankaHandAdapter, sample: JointSample, now: float, reason: str
) -> None:
    observation = adapter.observe(sample, now)
    assert observation['position'].status is ReadingStatus.INVALID
    assert reason in observation['position'].reason
    assert observation['aperture'].value is None


def test_the_allowed_age_is_configurable(catalog: CapabilityCatalog) -> None:
    strict = FrankaHandAdapter(catalog.get('franka_hand', 'trajectory'), max_age=0.05)
    assert strict.observe(_sample(), now=10.1)['position'].status is ReadingStatus.STALE
    with pytest.raises(AdapterError, match='max_age'):
        FrankaHandAdapter(catalog.get('franka_hand', 'trajectory'), max_age=0.0)


def test_joint_state_messages_are_converted() -> None:
    message = JointState()
    message.header.stamp.sec = 12
    message.header.stamp.nanosec = 500_000_000
    message.name = list(JOINTS)
    message.position = [0.01, 0.012]
    message.velocity = [NAN, NAN]
    sample = JointSample.from_message(message)
    assert sample.stamp == pytest.approx(12.5)
    assert sample.position('finger_joint2') == pytest.approx(0.012)
    assert sample.position('finger_joint3') is None
    assert sample.efforts == ()


@pytest.mark.parametrize(
    'status, value, reason',
    [
        (ReadingStatus.MEASURED, None, ''),
        (ReadingStatus.ESTIMATED, NAN, ''),
        (ReadingStatus.STALE, 0.01, ''),
        (ReadingStatus.UNAVAILABLE, 0.0, 'not provided'),
        (ReadingStatus.MISSING, None, ''),
    ],
)
def test_readings_carry_a_value_only_when_there_is_one(
    status: ReadingStatus, value: float | None, reason: str
) -> None:
    with pytest.raises(ValueError):
        Reading(status, 'm', value, reason)

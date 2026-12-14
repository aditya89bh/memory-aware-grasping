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
"""The common controller policy interface (04B C12)."""

from pathlib import Path

from grasping_control.application.conventional import ConventionalController
from grasping_control.application.grippers import create_session
from grasping_control.application.policy import (
    ADAPTIVE,
    CONVENTIONAL,
    GraspPolicy,
    MEMORY_AWARE,
    PolicyDescription,
)
from grasping_control.application.profiles import load_profiles
from grasping_control.application.recording import RECORD_SCHEMA, trial_record
from grasping_control.application.selection import TaskContext
from grasping_control.application.testing import FakeObservations, SimulatedGripper
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
PROFILES = load_profiles(CATALOG, CONFIG / 'conventional_profiles.yaml', CONFIG)


def _conventional() -> ConventionalController:
    observations = FakeObservations(time=10.0)
    joints = ('finger_joint1', 'finger_joint2')
    gripper = SimulatedGripper(
        observations=observations,
        aperture_of=lambda finger: 2.0 * finger,
        joint_state=lambda a: (joints, (a / 2.0, a / 2.0)),
        object_width_m=0.05,
        aperture_m=0.04,
    )
    gripper.publish()
    session = create_session(
        CATALOG, 'franka_hand', 'trajectory', gripper, observations, config_dir=CONFIG
    )
    session.clock = lambda: observations.time

    def sleep(dt: float) -> None:
        gripper.advance(dt)
        session.poll()

    return ConventionalController(session, PROFILES, sleep=sleep, clock=lambda: observations.time)


def test_the_conventional_controller_is_a_policy() -> None:
    policy: GraspPolicy = _conventional()
    description = policy.describe()
    assert description.kind == CONVENTIONAL
    assert not description.adapts_within_trial and not description.uses_memory
    assert (description.config_version, description.config_status) == ('0.3.0', 'frozen')
    assert description.config_sha256 == PROFILES.sha256


def test_every_trial_record_carries_the_policy_record() -> None:
    trial = _conventional().run(TaskContext.from_mapping({'trial_id': 'trial-1'}))
    record = trial_record(trial)
    assert record['schema'] == RECORD_SCHEMA
    assert record['policy'] == {'kind': CONVENTIONAL, 'adjustments': [], 'decisions': []}


def test_only_the_memory_aware_policy_uses_memory() -> None:
    # 05A C19 implements the memory-aware policy; it, and only it, uses memory.
    with pytest.raises(ValueError, match='not implemented'):
        PolicyDescription('learned', 's', 'v', 'seed', '', adapts_within_trial=True)
    with pytest.raises(ValueError, match='memory'):
        PolicyDescription(MEMORY_AWARE, 's', 'v', 'seed', '', adapts_within_trial=True)
    with pytest.raises(ValueError, match='memory'):
        PolicyDescription(ADAPTIVE, 's', 'v', 'seed', '', True, uses_memory=True)
    with pytest.raises(ValueError, match='memory'):
        PolicyDescription(CONVENTIONAL, 's', 'v', 'seed', '', False, uses_memory=True)
    described = PolicyDescription(MEMORY_AWARE, 's', 'v', 'seed', '', True, uses_memory=True)
    assert described.to_record()['uses_memory'] is True

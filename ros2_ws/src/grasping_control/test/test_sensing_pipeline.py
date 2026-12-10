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
The production sensing pipeline from joint states, through the real adapters (04B C05).

Joint state -> gripper adapter (validity) -> position observation ->
velocity -> contact -> loss -> retention evidence, for both grippers:
empty closures, object stalls, invalid positions, quantised positions and
communication delays. The recorded MuJoCo trials are replayed through the
same pipeline by benchmarks/adaptive_sensing/production.py.
"""

from collections.abc import Sequence
from dataclasses import dataclass, field
import math
from pathlib import Path

from grasping_control.adapters.common import GripperAdapter, JointSample
from grasping_control.adapters.franka import FrankaHandAdapter
from grasping_control.adapters.robotiq import RobotiqAdapter
from grasping_control.application.records import ObservationSnapshot, Stamp
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits
from grasping_control.sensing.calibration import load_calibrations, SensingCalibration
from grasping_control.sensing.contact import (
    ClosingCommand,
    ContactMonitor,
    ContactState,
    DEFAULT_CONTACT,
)
from grasping_control.sensing.observations import position_observation, PositionObservation
from grasping_control.sensing.retention import (
    DEFAULT_LOSS,
    LossMonitor,
    LossState,
    post_load_retention,
    RetentionEvidence,
)
from grasping_control.sensing.testing import closing_profile, quantize
from grasping_control.sensing.velocity import VelocityEstimator
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
CALIBRATIONS = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
ADAPTERS: dict[str, GripperAdapter] = {
    'franka_hand': FrankaHandAdapter(CATALOG.get('franka_hand', 'trajectory')),
    'robotiq_2f85': RobotiqAdapter.with_calibration(
        CATALOG.get('robotiq_2f85', 'trajectory'), CONFIG / 'robotiq_2f85_aperture.yaml'
    ),
}
COMMANDS = {'franka_hand': (0.04, 0.0, 0.1), 'robotiq_2f85': (0.0, 0.776, 1.5)}
OBJECT = {'franka_hand': 0.015, 'robotiq_2f85': 0.45}
EMPTY = {'franka_hand': -0.0004, 'robotiq_2f85': 0.789}
RESOLUTION = {'franka_hand': 0.00005, 'robotiq_2f85': 0.8 / 255}
GRIPPERS = pytest.mark.parametrize('gripper', ['franka_hand', 'robotiq_2f85'])


def joint_state(gripper: str, stamp: float, position: float) -> JointSample:
    """Return the joint state the simulation publishes (both Franka fingers equal)."""
    if gripper == 'franka_hand':
        return JointSample(stamp, ('finger_joint1', 'finger_joint2'), (position, position))
    return JointSample(stamp, ('left_driver_joint',), (position,))


@dataclass
class Pipeline:
    """The production sensing chain for one closing command and its hold."""

    gripper: str
    calibration: SensingCalibration = field(init=False)
    contact: ContactMonitor = field(init=False)
    velocity: VelocityEstimator = field(default_factory=VelocityEstimator)
    observations: list[PositionObservation] = field(default_factory=list)
    states: list[ContactState] = field(default_factory=list)

    def __post_init__(self) -> None:
        """Bind the calibration and the command."""
        self.calibration = CALIBRATIONS[self.gripper]
        start, target, speed = COMMANDS[self.gripper]
        self.contact = ContactMonitor(
            self.calibration,
            ClosingCommand(start, target, speed, 10.0),
            DEFAULT_CONTACT[self.gripper],
        )

    def feed(self, sample: JointSample | None, now: float) -> PositionObservation:
        """Observe ``sample`` at ``now`` through the adapter and update the chain."""
        adapter = ADAPTERS[self.gripper]
        snapshot = ObservationSnapshot(
            adapter.observe(sample, now), adapter.backend, Stamp(now, now)
        )
        obs = position_observation(snapshot, self.calibration)
        self.observations.append(obs)
        self.states.append(self.contact.update(obs, self.velocity.update(obs)).state)
        return obs


def _close(
    gripper: str,
    stop_at: float,
    resolution: float = 0.0,
    delay: float = 0.0,
    duration: float = 0.8,
) -> Pipeline:
    pipeline = Pipeline(gripper)
    start, _, speed = COMMANDS[gripper]
    calibration = CALIBRATIONS[gripper]
    for t, p in closing_profile(calibration, start, speed, stop_at, duration):
        value = quantize(p, resolution) if resolution else p
        pipeline.feed(joint_state(gripper, 10.0 + t, value), 10.0 + t + delay)
    return pipeline


@GRIPPERS
def test_an_object_closure_gives_potential_contact_and_retention_evidence(gripper: str) -> None:
    pipeline = _close(gripper, OBJECT[gripper])
    assert pipeline.states[-1] is ContactState.POTENTIAL_CONTACT
    held = pipeline.observations[-1].value
    assert held is not None
    loss = LossMonitor(pipeline.calibration, held, DEFAULT_LOSS[gripper])
    velocity = VelocityEstimator()
    window = [
        pipeline.feed(joint_state(gripper, 11.0 + 0.01 * k, held), 11.0 + 0.01 * k)
        for k in range(50)
    ]
    assert all(loss.update(o, velocity.update(o)).state is LossState.NOT_INDICATED for o in window)
    evidence = post_load_retention(pipeline.calibration, window[-20:], True, None)
    assert evidence.evidence is RetentionEvidence.CONSISTENT_WITH_RETENTION
    assert not evidence.confirmed


@GRIPPERS
def test_an_empty_closure_is_never_contact(gripper: str) -> None:
    pipeline = _close(gripper, EMPTY[gripper])
    assert ContactState.POTENTIAL_CONTACT not in pipeline.states
    assert pipeline.states[-1] is ContactState.AT_CLOSED_STOP
    evidence = post_load_retention(pipeline.calibration, pipeline.observations[-10:], True)
    assert evidence.evidence is RetentionEvidence.CONSISTENT_WITH_LOSS


@GRIPPERS
def test_quantised_positions(gripper: str) -> None:
    assert _close(gripper, OBJECT[gripper], RESOLUTION[gripper]).states[-1] is (
        ContactState.POTENTIAL_CONTACT
    )
    empty = _close(gripper, EMPTY[gripper], RESOLUTION[gripper])
    assert ContactState.POTENTIAL_CONTACT not in empty.states


@GRIPPERS
def test_a_delay_below_the_freshness_limit_changes_nothing(gripper: str) -> None:
    on_time = _close(gripper, OBJECT[gripper])
    delayed = _close(gripper, OBJECT[gripper], delay=0.08)
    assert delayed.states == on_time.states
    assert delayed.observations[-1].age == pytest.approx(0.08)


@GRIPPERS
def test_a_delay_beyond_the_freshness_limit_is_stale_and_indeterminate(gripper: str) -> None:
    adapter = ADAPTERS[gripper]
    pipeline = _close(gripper, OBJECT[gripper], delay=adapter.max_age + 0.1)
    assert all(o.status.value == 'stale' for o in pipeline.observations)
    assert set(pipeline.states) == {ContactState.INDETERMINATE}
    evidence = post_load_retention(pipeline.calibration, pipeline.observations[-10:], True)
    assert evidence.evidence is RetentionEvidence.UNKNOWN


@GRIPPERS
def test_missing_and_invalid_joint_states_are_indeterminate(gripper: str) -> None:
    pipeline = Pipeline(gripper)
    assert not pipeline.feed(None, 10.0).valid
    assert not pipeline.feed(joint_state(gripper, 10.01, math.nan), 10.01).valid
    assert not pipeline.feed(JointSample(10.02, ('other',), (0.1,)), 10.02).valid
    assert set(pipeline.states) == {ContactState.INDETERMINATE}
    statuses: Sequence[str] = [o.status.value for o in pipeline.observations]
    assert statuses == ['missing', 'invalid', 'missing']


def test_a_franka_finger_past_the_soft_limit_is_unknown_not_a_failure() -> None:
    pipeline = Pipeline('franka_hand')
    window = [
        pipeline.feed(joint_state('franka_hand', 12.0 + 0.01 * k, -0.009), 12.0 + 0.01 * k)
        for k in range(10)
    ]
    assert all(o.status.value == 'out_of_range' and o.raw == -0.009 for o in window)
    evidence = post_load_retention(pipeline.calibration, window, True)
    assert evidence.evidence is RetentionEvidence.UNKNOWN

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
"""Potential-contact detection: object stalls, empty closures, invalid and delayed data (C03)."""

from collections.abc import Iterable
from pathlib import Path

from grasping_control.adapters.common import ReadingStatus
from grasping_control.sensing.calibration import load_calibrations, SensingCalibration
from grasping_control.sensing.contact import (
    ClosingCommand,
    ContactAssessment,
    ContactConfig,
    ContactDetector,
    ContactMonitor,
    ContactState,
    DEFAULT_CONTACT,
)
from grasping_control.sensing.observations import PositionObservation
from grasping_control.sensing.testing import closing_profile, observation, stream, with_status
from grasping_control.sensing.velocity import VelocityConfig, VelocityEstimator
import pytest

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CALIBRATIONS = load_calibrations(CONFIG / 'adaptive_sensing.yaml')
FRANKA = CALIBRATIONS['franka_hand']
ROBOTIQ = CALIBRATIONS['robotiq_2f85']
# The frozen conventional commands: Franka 0.1 m/s per finger to 0 m less
# a margin; Robotiq 1.5 rad/s to 0.8 rad.
COMMANDS = {
    'franka_hand': (0.04, -0.001, 0.1),
    'robotiq_2f85': (0.0, 0.8, 1.5),
}
# Where an object of about 30 mm stops the fingers.
OBJECT_STOP = {'franka_hand': 0.015, 'robotiq_2f85': 0.45}


def _monitor(
    calibration: SensingCalibration, target: float | None = None, rate_hz: float = 100.0
) -> tuple[ContactMonitor, VelocityEstimator]:
    start, close, speed = COMMANDS[calibration.gripper_id]
    command = ClosingCommand(start, close if target is None else target, speed, 10.0)
    return (
        ContactMonitor(calibration, command, DEFAULT_CONTACT[calibration.gripper_id]),
        VelocityEstimator(VelocityConfig(rate_hz=rate_hz)),
    )


def _run(
    calibration: SensingCalibration,
    observations: Iterable[PositionObservation],
    target: float | None = None,
    rate_hz: float = 100.0,
) -> list[ContactAssessment]:
    monitor, velocity = _monitor(calibration, target, rate_hz)
    return [monitor.update(o, velocity.update(o)) for o in observations]


def _first(assessments: list[ContactAssessment], state: ContactState) -> ContactAssessment:
    return next(a for a in assessments if a.state is state)


def _profile(
    calibration: SensingCalibration, stop_at: float, duration: float = 0.8
) -> list[tuple[float, float]]:
    start, _, speed = COMMANDS[calibration.gripper_id]
    return closing_profile(calibration, start, speed, stop_at, duration)


@pytest.mark.parametrize('calibration', [FRANKA, ROBOTIQ], ids=lambda c: c.gripper_id)
def test_an_object_stall_is_a_potential_contact(calibration: SensingCalibration) -> None:
    samples = _profile(calibration, OBJECT_STOP[calibration.gripper_id])
    start, _, speed = COMMANDS[calibration.gripper_id]
    stopped = abs(OBJECT_STOP[calibration.gripper_id] - start) / speed
    assessments = _run(calibration, stream(calibration, samples))
    assert assessments[0].state is ContactState.NOT_MOVING_YET
    assert any(a.state is ContactState.FREE_MOTION for a in assessments)
    contact = _first(assessments, ContactState.POTENTIAL_CONTACT)
    # The velocity drop fires two samples after the stop, before the 50 ms stall.
    assert contact.detector is ContactDetector.VELOCITY_DROP
    assert 0.0 < contact.stamp - (10.0 + stopped) <= 0.03  # type: ignore[operator]
    assert assessments[-1].state is ContactState.POTENTIAL_CONTACT
    assert assessments[-1].first_contact_stamp == contact.stamp
    assert 'not an object' not in assessments[-1].reason
    assert 'an object, a jam or soft contact' in assessments[-1].reason


@pytest.mark.parametrize('calibration', [FRANKA, ROBOTIQ], ids=lambda c: c.gripper_id)
def test_the_stall_alone_detects_within_the_50_ms_window(calibration: SensingCalibration) -> None:
    # Without velocity estimates, the stall detector alone.
    monitor, _ = _monitor(calibration)
    samples = _profile(calibration, OBJECT_STOP[calibration.gripper_id])
    start, _, speed = COMMANDS[calibration.gripper_id]
    stopped = 10.0 + abs(OBJECT_STOP[calibration.gripper_id] - start) / speed
    assessments = [monitor.update(o) for o in stream(calibration, samples)]
    contact = _first(assessments, ContactState.POTENTIAL_CONTACT)
    assert contact.detector is ContactDetector.STALL
    assert 0.04 <= contact.stamp - stopped <= 0.061  # type: ignore[operator]


@pytest.mark.parametrize(
    ('calibration', 'stop'),
    [(FRANKA, 0.0), (FRANKA, -0.0004), (ROBOTIQ, 0.789), (ROBOTIQ, 0.776)],
    ids=['franka_0', 'franka_past', 'robotiq_mechanical', 'robotiq_pads'],
)
def test_an_empty_closure_is_a_mechanical_stop_not_contact(
    calibration: SensingCalibration, stop: float
) -> None:
    assessments = _run(calibration, stream(calibration, _profile(calibration, stop)))
    assert all(not a.potential_contact for a in assessments)
    assert assessments[-1].state is ContactState.AT_CLOSED_STOP
    assert 'no object evidence' in assessments[-1].reason
    assert assessments[-1].first_contact_stamp is None


def test_the_gate_is_what_separates_the_robotiq_stop_from_contact() -> None:
    # The same empty closure with a calibration that has no usable gate is a
    # stall short of the 0.8 rad command: exactly the 04A false alarm.
    ungated = type(ROBOTIQ)('robotiq_2f85', 'left_driver_joint', 'rad', 1.0, 0.85, 0.001, 0.0)
    samples = _profile(ROBOTIQ, 0.789)
    assessments = _run(ungated, stream(ungated, samples))
    assert assessments[-1].state is ContactState.POTENTIAL_CONTACT


@pytest.mark.parametrize('calibration', [FRANKA, ROBOTIQ], ids=lambda c: c.gripper_id)
def test_reaching_a_free_target_is_not_contact(calibration: SensingCalibration) -> None:
    target = OBJECT_STOP[calibration.gripper_id]
    assessments = _run(calibration, stream(calibration, _profile(calibration, target)), target)
    assert all(not a.potential_contact for a in assessments)
    assert assessments[-1].state is ContactState.AT_TARGET


def test_a_slow_start_is_not_a_stall() -> None:
    samples = [(k * 0.01, 0.04) for k in range(20)] + [
        (0.2 + k * 0.01, 0.04 - 0.001 * k) for k in range(1, 10)
    ]
    assessments = _run(FRANKA, stream(FRANKA, samples))
    assert all(a.state is ContactState.NOT_MOVING_YET for a in assessments[:20])
    assert assessments[-1].state is ContactState.FREE_MOTION


@pytest.mark.parametrize('calibration', [FRANKA, ROBOTIQ], ids=lambda c: c.gripper_id)
def test_drift_away_from_the_target_then_a_pause_is_not_a_stall(
    calibration: SensingCalibration,
) -> None:
    # Fingers still settling open after an earlier opening command creep
    # away from the target by more than the stall tolerance, then rest
    # before the closing trajectory starts: no closing motion, no contact.
    start, _, _ = COMMANDS[calibration.gripper_id]
    away = (
        -calibration.closing_sign
        * 5
        * DEFAULT_CONTACT[calibration.gripper_id].stall_motion_tolerance
    )
    samples = [(k * 0.01, start + away * k / 10) for k in range(11)] + [
        (0.1 + k * 0.01, start + away) for k in range(1, 21)
    ]
    assessments = _run(calibration, stream(calibration, samples))
    assert all(not a.potential_contact for a in assessments)
    assert assessments[-1].state is ContactState.NOT_MOVING_YET


def test_an_opening_command_is_not_assessed() -> None:
    monitor = ContactMonitor(
        FRANKA, ClosingCommand(0.01, 0.04, 0.1), DEFAULT_CONTACT['franka_hand']
    )
    result = monitor.update(observation(FRANKA, 0.02, 10.0))
    assert result.state is ContactState.UNSUPPORTED


@pytest.mark.parametrize(
    'status',
    [
        ReadingStatus.STALE,
        ReadingStatus.OUT_OF_RANGE,
        ReadingStatus.MISSING,
        ReadingStatus.INVALID,
    ],
)
def test_invalid_positions_are_indeterminate_and_not_bridged(status: ReadingStatus) -> None:
    samples = _profile(ROBOTIQ, 0.45)
    observations = list(stream(ROBOTIQ, samples))
    stop = next(i for i, (_, p) in enumerate(samples) if p >= 0.45)
    # Invalid readings every other sample from the stop on: no window of
    # valid samples covers 50 ms, and no two consecutive low velocities.
    for i in range(stop, len(observations), 2):
        observations[i] = with_status(observations[i], status)
    assessments = _run(ROBOTIQ, observations)
    for i in range(stop, len(observations), 2):
        assert assessments[i].state is ContactState.INDETERMINATE
        assert status.value in assessments[i].reason
    assert all(not a.potential_contact for a in assessments)


def test_an_invalid_reading_is_never_contact_even_at_an_object_position() -> None:
    monitor, velocity = _monitor(FRANKA)
    obs = with_status(observation(FRANKA, 0.015, 10.2), ReadingStatus.OUT_OF_RANGE)
    assert monitor.update(obs, velocity.update(obs)).state is ContactState.INDETERMINATE


@pytest.mark.parametrize(
    ('calibration', 'resolution'),
    [(ROBOTIQ, 0.8 / 255), (FRANKA, 0.0001)],
    ids=['robotiq_256_counts', 'franka_0.1mm'],
)
def test_quantised_positions_still_separate_contact_from_the_stop(
    calibration: SensingCalibration, resolution: float
) -> None:
    contact = _run(
        calibration,
        stream(
            calibration, _profile(calibration, OBJECT_STOP[calibration.gripper_id]), resolution
        ),
    )
    assert contact[-1].state is ContactState.POTENTIAL_CONTACT
    stop = 0.789 if calibration is ROBOTIQ else 0.0
    empty = _run(calibration, stream(calibration, _profile(calibration, stop), resolution))
    assert not any(a.potential_contact for a in empty)


def test_slow_quantised_motion_gives_false_contacts() -> None:
    # A documented limit, not a fix: the Robotiq at 0.1 rad/s moves a third
    # of a 256-count step per 10 ms, so 50 ms can pass without a visible
    # change and the finite difference is zero two samples in three. Both
    # rules then report potential contact during free motion. The stall
    # tolerance must exceed the resolution's dwell at the commanded speed.
    resolution = 0.8 / 255
    samples = closing_profile(ROBOTIQ, 0.0, 0.1, 0.45, 1.0)  # still moving at 1 s
    monitor = ContactMonitor(
        ROBOTIQ, ClosingCommand(0.0, 0.8, 0.1), DEFAULT_CONTACT['robotiq_2f85']
    )
    velocity = VelocityEstimator()
    assessments = [
        monitor.update(o, velocity.update(o)) for o in stream(ROBOTIQ, samples, resolution)
    ]
    false = [a for a in assessments if a.potential_contact]
    assert false, 'expected false detections in slow quantised motion'
    # Unquantised, the same motion gives none.
    monitor = ContactMonitor(
        ROBOTIQ, ClosingCommand(0.0, 0.8, 0.1), DEFAULT_CONTACT['robotiq_2f85']
    )
    velocity = VelocityEstimator()
    clean = [monitor.update(o, velocity.update(o)) for o in stream(ROBOTIQ, samples)]
    assert not any(a.potential_contact for a in clean)


def test_delayed_and_bursty_observations_use_their_stamps() -> None:
    # Communication delay: observations arrive late and in bursts; the
    # stamps are those of the joint states, so the detection time is the
    # same, only reported later.
    samples = _profile(FRANKA, 0.015)
    on_time = _run(FRANKA, stream(FRANKA, samples))
    delayed = [
        observation(FRANKA, p, 10.0 + t, received=10.0 + t + 0.08 * ((k % 4) == 0))
        for k, (t, p) in enumerate(samples)
    ]
    late = _run(FRANKA, delayed)
    assert _first(late, ContactState.POTENTIAL_CONTACT).stamp == pytest.approx(
        _first(on_time, ContactState.POTENTIAL_CONTACT).stamp
    )


def test_a_gap_in_the_stream_delays_but_does_not_invent_a_stall() -> None:
    samples = _profile(FRANKA, 0.015)
    stop = next(i for i, (_, p) in enumerate(samples) if p <= 0.015)
    lost = slice(stop + 1, stop + 8)  # 80 ms of messages lost after the stop
    kept = [s for i, s in enumerate(samples) if not lost.start <= i < lost.stop]
    assessments = _run(FRANKA, stream(FRANKA, kept))
    contact = _first(assessments, ContactState.POTENTIAL_CONTACT)
    # The first sample after the gap is a new window: the velocity across
    # the gap is not used, and the stall needs the window covered again.
    assert contact.stamp is not None and contact.stamp > 10.0 + samples[stop + 8][0]


def test_duplicate_observations_do_not_advance_detection() -> None:
    samples = _profile(ROBOTIQ, 0.45)
    doubled = [o for o in stream(ROBOTIQ, samples) for _ in (0, 1)]
    once = _run(ROBOTIQ, stream(ROBOTIQ, samples))
    twice = _run(ROBOTIQ, doubled)
    assert _first(twice, ContactState.POTENTIAL_CONTACT).stamp == (
        _first(once, ContactState.POTENTIAL_CONTACT).stamp
    )


def test_the_config_rejects_unusable_thresholds() -> None:
    with pytest.raises(ValueError):
        ContactConfig(stall_motion_tolerance=0.0, target_tolerance=0.01)
    with pytest.raises(ValueError):
        ContactConfig(0.001, 0.01, velocity_drop_fraction=1.0)
    with pytest.raises(ValueError):
        ContactConfig(0.001, 0.01, velocity_confirm_samples=0)
    with pytest.raises(ValueError):
        ClosingCommand(0.0, 0.8, 0.0)

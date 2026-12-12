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
"""Experimental sensing prototypes: catalogue, velocity estimation, contact estimates."""

import math

from grasping_control.experimental import detection, signals, velocity
from grasping_control.experimental.signals import Availability, SignalClass
import pytest


def test_every_signal_is_disabled_by_default() -> None:
    assert signals.CATALOGUE
    assert all(not entry.enabled_by_default for entry in signals.CATALOGUE)
    with pytest.raises(signals.ExperimentalDisabledError, match='disabled'):
        signals.require_enabled('joint_velocity_estimate')
    assert signals.require_enabled('fingertip_touch', frozenset({'fingertip_touch'}))


def test_privileged_signals_are_never_enabled() -> None:
    name = 'object_state_and_contacts'
    assert signals.spec(name).signal_class is SignalClass.PRIVILEGED
    with pytest.raises(signals.ExperimentalDisabledError, match='evaluator only'):
        signals.require_enabled(name, frozenset({name}))
    with pytest.raises(ValueError, match='evaluator only'):
        signals.SignalSpec(
            'leak',
            SignalClass.PRIVILEGED,
            {'g': 'm'},
            {'g': Availability.NATIVE},
            {},
            'none',
            '',
            '',
        )


def test_the_catalogue_does_not_invent_capabilities() -> None:
    effort = signals.spec('actuator_effort')
    assert effort.availability['franka_hand'] is Availability.NONE  # no force or current
    assert effort.unit['robotiq_2f85'] == 'N*m'  # a torque, never a current
    touch = signals.spec('fingertip_touch')
    assert touch.signal_class is SignalClass.INSTRUMENTED
    assert set(touch.availability.values()) == {Availability.ADD_ON}
    status = signals.spec('object_detection_status')
    assert status.signal_class is SignalClass.ESTIMATED
    assert 'grasp action result' in status.hardware_equivalent['franka_hand']


def _feed(estimator: object, samples: list[tuple[float, float]]) -> list[float | None]:
    return [estimator.update(t, p) for t, p in samples]  # type: ignore[attr-defined]


@pytest.mark.parametrize(
    'estimator',
    [velocity.FiniteDifference(), velocity.WindowRegression(0.05), velocity.LowPass(0.02)],
)
def test_a_constant_velocity_is_recovered(estimator: object) -> None:
    samples = [(0.01 * k, 0.5 * 0.01 * k) for k in range(30)]
    estimates = _feed(estimator, samples)
    assert estimates[0] is None
    assert estimates[-1] == pytest.approx(0.5)


def test_repeated_or_reordered_stamps_are_ignored() -> None:
    for estimator in (
        velocity.FiniteDifference(),
        velocity.WindowRegression(0.05),
        velocity.LowPass(0.02),
    ):
        estimates = _feed(estimator, [(0.0, 0.0), (0.01, 0.01), (0.01, 0.5), (0.005, 9.0)])
        assert estimates[2:] == [None, None]  # never a division by zero
        assert estimator.update(0.02, 0.02) == pytest.approx(1.0)


def test_filtering_reduces_quantisation_noise() -> None:
    resolution = 0.8 / 255  # rad per count: the Robotiq stroke over 256 counts (arithmetic)
    samples = [(0.01 * k, velocity.quantize(0.3 * 0.01 * k, resolution)) for k in range(100)]
    raw = [v for v in _feed(velocity.FiniteDifference(), samples) if v is not None]
    smooth = [v for v in _feed(velocity.WindowRegression(0.1), samples) if v is not None]
    raw_error = max(abs(v - 0.3) for v in raw[20:])
    smooth_error = max(abs(v - 0.3) for v in smooth[20:])
    assert raw_error > 0.1
    assert smooth_error < raw_error / 3


def test_quantize() -> None:
    assert velocity.quantize(0.0123, 0.005) == pytest.approx(0.01)
    assert velocity.quantize(0.0123, 0.0) == 0.0123


# A Robotiq-like closing: driver 0 -> 0.8 rad at 1 rad/s, sampled at 100 Hz.
CLOSING = detection.Command(stamp=0.0, start=0.0, target=0.8, speed=1.0, closing_sign=1.0)


def _motion(stop_at: float | None) -> list[tuple[float, float]]:
    """Positions following the ramp with a 20 ms lag, stopped at ``stop_at`` (None: free)."""
    samples = []
    for k in range(150):
        t = 0.01 * k
        position = CLOSING.reference(max(t - 0.02, 0.0))
        if stop_at is not None:
            position = min(position, stop_at)
        samples.append((t, position))
    return samples


def _first(detector: detection.StallDetector, samples: list[tuple[float, float]]) -> float | None:
    for t, p in samples:
        if detector.update(t, p):
            return t
    return None


def test_free_motion_is_not_a_stall() -> None:
    detector = detection.StallDetector(CLOSING, 0.002, 0.05, 0.01)
    assert _first(detector, _motion(None)) is None  # stops at the target: no contact


def test_stopping_short_of_the_target_is_a_stall() -> None:
    detector = detection.StallDetector(CLOSING, 0.002, 0.05, 0.01)
    detected = _first(detector, _motion(0.4))
    assert detected is not None
    assert 0.42 <= detected <= 0.5  # the fingers stop at 0.42 s; 50 ms window


def test_the_ramp_lag_detects_the_stop_early() -> None:
    detector = detection.RampLagDetector(CLOSING, 0.05)
    first = next(t for t, p in _motion(0.4) if detector.update(t, p))
    assert first == pytest.approx(0.47, abs=0.011)  # 50 mrad behind the ramp
    free = detection.RampLagDetector(CLOSING, 0.05)
    assert not any(free.update(t, p) for t, p in _motion(None))


def test_the_velocity_drop_detector_needs_motion_first() -> None:
    detector = detection.VelocityDropDetector(CLOSING, 0.5, 0.01)
    assert not detector.update(0.0, 0.0)  # at rest before moving: not armed
    assert not detector.update(0.1, 0.9)
    assert detector.update(0.4, 0.0)  # stopped short


def test_the_status_cannot_tell_an_object_from_the_target() -> None:
    assert detection.object_status(CLOSING, 0.3, False, 0.01) is detection.ObjectStatus.MOVING
    stopped = detection.object_status(CLOSING, 0.4, True, 0.01)
    assert stopped is detection.ObjectStatus.CONTACT_CLOSING
    at_target = detection.object_status(CLOSING, 0.795, True, 0.01)
    assert at_target is detection.ObjectStatus.AT_REQUESTED
    opening = detection.Command(0.0, 0.8, 0.0, 1.0, 1.0)
    assert (
        detection.object_status(opening, 0.5, True, 0.01) is detection.ObjectStatus.CONTACT_OPENING
    )


def test_the_status_past_the_target_is_at_requested() -> None:
    past = detection.object_status(CLOSING, 0.85, True, 0.01)  # beyond a soft joint limit
    assert past is detection.ObjectStatus.AT_REQUESTED
    franka = detection.Command(0.0, 0.03, 0.0, 0.1, -1.0)
    assert detection.object_status(franka, -0.0084, True, 0.002) is (
        detection.ObjectStatus.AT_REQUESTED
    )
    assert detection.object_status(franka, 0.01, True, 0.002) is (
        detection.ObjectStatus.CONTACT_CLOSING
    )
    opening = detection.Command(0.0, 0.8, 0.0, 1.0, 1.0)
    past_open = detection.object_status(opening, -0.003, True, 0.01)
    assert past_open is detection.ObjectStatus.AT_REQUESTED


def test_the_closed_stop_and_the_franka_window() -> None:
    assert detection.at_closed_stop(0.789, 0.8, 1.0, 0.015)
    assert not detection.at_closed_stop(0.6, 0.8, 1.0, 0.015)
    assert detection.at_closed_stop(-0.0006, 0.0, -1.0, 0.001)  # Franka finger at 0
    assert detection.franka_grasp_window(0.031, 0.03, 0.005, 0.005)
    assert not detection.franka_grasp_window(0.02, 0.03, 0.005, 0.005)
    assert math.isfinite(CLOSING.reference(10.0)) and CLOSING.reference(10.0) == 0.8

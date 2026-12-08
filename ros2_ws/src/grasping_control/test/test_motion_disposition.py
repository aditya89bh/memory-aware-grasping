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
"""Verifying stationary fingers from the observed aperture."""

from pathlib import Path

from grasping_control.adapters.common import JointSample
from grasping_control.adapters.franka import FINGER_JOINTS, FrankaHandAdapter
from grasping_control.application.motion import MotionMonitor, MotionSettings
from grasping_control.application.records import MotionDisposition, ObservationSnapshot, Stamp
from grasping_control.capabilities import load_capabilities
from grasping_control.limits import load_limits

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CATALOG = load_capabilities(CONFIG / 'capabilities.yaml', load_limits(CONFIG / 'grippers.yaml'))
ADAPTER = FrankaHandAdapter(CATALOG.get('franka_hand', 'parallel_gripper'))
M = MotionDisposition


def _snap(stamp: float, finger: float, now: float | None = None) -> ObservationSnapshot:
    sample = JointSample(stamp, FINGER_JOINTS, (finger, finger))
    observation = ADAPTER.observe(sample, stamp if now is None else now)
    return ObservationSnapshot(observation, 'parallel_gripper', Stamp.now())


def test_stationary_needs_a_full_window() -> None:
    monitor = MotionMonitor(MotionSettings(window_s=0.25, tolerance_m=0.0005))
    monitor.add(_snap(1.0, 0.03))
    motion, why = monitor.disposition(_snap(1.1, 0.03))
    assert motion is M.UNKNOWN and 'over 0.100 s only' in why
    monitor.add(_snap(1.2, 0.03))
    assert monitor.disposition(_snap(1.25, 0.0301))[0] is M.STATIONARY  # 0.2 mm aperture


def test_motion_beyond_the_tolerance_is_moving() -> None:
    monitor = MotionMonitor()
    for k in range(5):
        monitor.add(_snap(1.0 + 0.1 * k, 0.03 - 0.001 * k))
    motion, why = monitor.disposition(_snap(1.5, 0.025))
    assert motion is M.MOVING and why.startswith('aperture changed')


def test_only_current_and_new_readings_count() -> None:
    monitor = MotionMonitor()
    monitor.add(_snap(1.0, 0.03, now=5.0))  # stale: ignored
    monitor.add(_snap(2.0, 0.03))
    monitor.add(_snap(2.0, 0.01))  # same stamp: ignored
    monitor.add(_snap(1.5, 0.01))  # older: ignored
    assert monitor.disposition(_snap(2.3, 0.03))[0] is M.STATIONARY
    motion, why = monitor.disposition(_snap(2.3, 0.03, now=4.0))
    assert motion is M.UNKNOWN and why == 'no current aperture observation'
    motion, why = monitor.disposition(_snap(2.2, 0.03))  # older than the history
    assert motion is M.UNKNOWN and 'not current' in why


def test_history_is_bounded() -> None:
    monitor = MotionMonitor(MotionSettings(history_s=1.0))
    monitor.add(_snap(1.0, 0.01))
    monitor.add(_snap(3.0, 0.03))
    motion, why = monitor.disposition(_snap(3.1, 0.03))  # the 1.0 s reading was dropped
    assert motion is M.UNKNOWN and 'over 0.100 s only' in why

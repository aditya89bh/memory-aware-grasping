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
Adapter for the simulated Franka hand.

Native interface (gateway): ``finger_joint1``, the opening of one finger in
m, a finger speed limit in m/s and an actuator (tendon) force limit in N.
``finger_joint2`` mirrors the first finger and is measured, not commanded.
"""

from __future__ import annotations

from grasping_control.adapters.common import (
    GripperAdapter,
    JointSample,
    NativeCommand,
    Reading,
    ReadingStatus,
    SampleState,
)
from grasping_control.limits import Range
from grasping_control.units import (
    aperture_from_finger,
    aperture_speed_from_finger_speed,
    finger_from_aperture,
    finger_speed_from_aperture_speed,
    finite,
)

# The measured joints in /joint_states.
FINGER_JOINTS = ('finger_joint1', 'finger_joint2')


class FrankaHandAdapter(GripperAdapter):
    """Translation between application quantities and the Franka hand."""

    GRIPPER_ID = 'franka_hand'
    # The simulated finger joint limit is soft: closing on nothing, a finger
    # was measured up to 0.65 mm below 0 in ROS 2 (assignment 03C), and
    # non-physical ejections drive it 5.7 mm and more beyond the range
    # (03D). 1 mm per finger lies in that gap.
    POSITION_STOP_TOLERANCE = 1e-3  # m per finger

    def command(
        self,
        aperture: float,
        aperture_speed: float | None = None,
        actuator_effort: float | None = None,
    ) -> NativeCommand:
        """
        Translate an aperture command into the native finger command.

        ``aperture``: total opening in m (both fingers), sent as the
        position of one finger (half of it). ``aperture_speed``: rate limit
        of the total opening in m/s, sent as the finger speed (half of it).
        ``actuator_effort``: limit on the simulated actuator force in N,
        passed unchanged. It is **not** a grasp force: the force on an
        object depends on the contact and is not commanded. None leaves an
        input to the gateway's default.
        """
        speed = None
        if aperture_speed is not None:
            speed = finger_speed_from_aperture_speed(aperture_speed)
        return self.native(finger_from_aperture(aperture), speed, actuator_effort)

    def native_command(
        self, aperture: float, speed: float | None = None, effort: float | None = None
    ) -> NativeCommand:
        """
        Return the checked native command for the common application interface.

        ``aperture``: total opening in m, sent as half of it to
        ``finger_joint1``. ``speed``: the native finger reference speed in
        m/s and ``effort``: the simulated tendon force limit in N, both
        unchanged (the application states them in native semantics).
        """
        return self.native(finger_from_aperture(aperture), speed, effort)

    def native(
        self,
        finger_position: float,
        finger_speed: float | None = None,
        actuator_effort: float | None = None,
    ) -> NativeCommand:
        """Return a command in native units (one finger: m and m/s; actuator force: N)."""
        return self.checked(
            NativeCommand(
                self.joint,
                finite(finger_position, 'finger position'),
                None if finger_speed is None else finite(finger_speed, 'finger speed'),
                None if actuator_effort is None else finite(actuator_effort, 'actuator effort'),
            )
        )

    def translated_limits(self) -> dict[str, Range]:
        """Aperture (and its rate, where speed is accepted): twice the finger's range."""
        ranges = {'aperture': _doubled(self.limits.position)}
        if self.limits.speed is not None:
            ranges['aperture_speed'] = _doubled(self.limits.speed)
        return ranges

    @staticmethod
    def aperture_of(command: NativeCommand) -> float:
        """Return the total aperture (m) that a native command asks for."""
        return aperture_from_finger(command.position)

    @staticmethod
    def aperture_speed_of(command: NativeCommand) -> float | None:
        """Return the aperture rate limit (m/s) of a native command, if it has one."""
        return None if command.speed is None else aperture_speed_from_finger_speed(command.speed)

    def _observed(self, sample: JointSample | None, state: SampleState) -> dict[str, Reading]:
        """
        Finger position (finger_joint1) and aperture (sum of both fingers), measured.

        The aperture is the raw sum, never clipped: a finger at its closed
        stop can make it slightly negative (within the stop tolerance, still
        measured, with a reason). If either finger is out of range, so is the
        aperture, with the raw sum as its value.
        """
        first, second = (self.joint_reading(sample, state, joint, 'm') for joint in FINGER_JOINTS)
        if first.value is not None and second.value is not None:
            # From one message: both are measured or stale unless one is out of range.
            worst = next(
                (r for r in (first, second) if r.status is ReadingStatus.OUT_OF_RANGE), first
            )
            reasons = [first.reason] + ([second.reason] if second.reason != first.reason else [])
            aperture = Reading(worst.status, 'm', first.value + second.value, _join(*reasons))
        else:
            failed = first if first.value is None else second
            aperture = Reading(failed.status, 'm', reason=failed.reason)
        return {'position': first, 'aperture': aperture}


def _doubled(finger: Range) -> Range:
    """Return a finger range as a total-aperture range (both fingers)."""
    default = None if finger.default is None else aperture_from_finger(finger.default)
    return Range(
        aperture_from_finger(finger.low),
        aperture_from_finger(finger.high),
        finger.unit,
        default,
    )


def _join(*reasons: str) -> str:
    return '; '.join(reason for reason in reasons if reason)

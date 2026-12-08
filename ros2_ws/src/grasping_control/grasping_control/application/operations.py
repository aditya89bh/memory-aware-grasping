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
Hold, stop and release: what each means, what was found, what is supported.

An operation is advertised only if the application implements it *and* it
was validated (``VALIDATED``); a capability profile cannot add one. The
findings come from the simulation investigations in
docs/simulation/control-hardening-results.md and
docs/simulation/controller-deactivation.md (force_pid: Franka hand and
Robotiq 2F-85); none of it is a hardware result.

release  Supported. An explicit command that opens to the release aperture
         (default: the widest) with the profile's speed and effort. Never
         issued by the application on its own: not on failure, timeout,
         cancellation, an UNKNOWN status or recovery. After a grasp, it is
         the only command accepted; a successful release ends that state.
hold     Unsupported. Holding would mean keeping a grip for a bounded time
         and knowing it held. Blockers: once a grasp goal ends the last
         target simply stays commanded (no hold behaviour of its own);
         cancelling holds the *measured* position, which relaxes a squeeze;
         and no backend observes retention, so a hold could not be
         verified. The HOLDING session state is therefore never entered.
stop     Unsupported. Stopping would mean ceasing commanded motion at once,
         whether or not a goal is active. Blockers: the gateway has no stop
         interface; cancelling the active goal (``CommandHandle.cancel``) is
         supported but only ends that goal, holding the measured position,
         and its effect is verified afterwards (motion disposition), not
         guaranteed; deactivating the controller is **not** a stop: with
         force_pid the last actuator force stays applied and the fingers
         keep moving until they meet an obstacle. There is no emergency stop
         in this system and none is claimed.
"""

from __future__ import annotations

from dataclasses import dataclass

from grasping_control.application.records import Operation


@dataclass(frozen=True)
class OperationFinding:
    """What was found about one operation."""

    operation: Operation
    supported: bool
    semantics: str
    blocker: str = ''  # why it is not supported ('' if it is)
    evidence: tuple[str, ...] = ()  # where the findings come from


VALIDATED = frozenset({Operation.OPEN, Operation.MOVE, Operation.GRASP, Operation.RELEASE})

FINDINGS = {
    Operation.RELEASE: OperationFinding(
        Operation.RELEASE,
        True,
        'explicit open to the release aperture; never automatic',
        evidence=('test/test_hold_stop_release.py', 'test/test_grasp_cycle_ros.py'),
    ),
    Operation.HOLD: OperationFinding(
        Operation.HOLD,
        False,
        'keep a grip for a bounded time and verify it held',
        'no hold behaviour after a grasp goal ends, cancelling relaxes a squeeze, '
        'and no backend observes retention',
        ('docs/simulation/control-hardening-results.md', 'test/test_cancellation_recovery_ros.py'),
    ),
    Operation.STOP: OperationFinding(
        Operation.STOP,
        False,
        'cease commanded motion at once, with or without an active goal',
        'the gateway has no stop interface; cancelling only ends the active goal; '
        'controller deactivation leaves the last force applied (not a stop)',
        (
            'docs/simulation/controller-deactivation.md',
            'test/test_controller_deactivation_ros.py',
        ),
    ),
}


def blocker(operation: Operation) -> str:
    """Return why the application does not offer ``operation`` ('' if it does)."""
    if operation in VALIDATED:
        return ''
    finding = FINDINGS.get(operation)
    return finding.blocker if finding else 'not implemented by the application'

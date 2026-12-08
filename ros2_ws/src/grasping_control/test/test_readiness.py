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

"""Unit tests of grasping_control.readiness."""

from grasping_control.readiness import assess, Observations, ReadinessLimits
import pytest

LIMITS = ReadinessLimits(controller_status_timeout=1.0, joint_state_timeout=0.5)
READY = Observations(
    action_server_ready=True,
    controller_state='active',
    controller_status_age=0.2,
    joint_state_age=0.01,
)


def codes(observations: Observations) -> list[str]:
    return [issue.code for issue in assess(observations, 'gripper_controller', LIMITS)]


def test_ready() -> None:
    assert codes(READY) == []


def test_ages_at_the_timeout_are_accepted() -> None:
    assert codes(Observations(True, 'active', 1.0, 0.5)) == []


@pytest.mark.parametrize(
    ('observations', 'expected'),
    [
        (Observations(False, 'active', 0.2, 0.01), ['action_unavailable']),
        (Observations(True, 'inactive', 0.2, 0.01), ['controller_inactive']),
        (Observations(True, 'unconfigured', 0.2, 0.01), ['controller_inactive']),
        (Observations(True, None, 0.2, 0.01), ['controller_missing']),
        (Observations(True, 'active', None, 0.01), ['controller_status_unknown']),
        (Observations(True, 'active', 1.01, 0.01), ['controller_status_unknown']),
        (Observations(True, 'active', 0.2, None), ['joint_states_stale']),
        (Observations(True, 'active', 0.2, 0.51), ['joint_states_stale']),
        (
            Observations(False, None, None, None),
            ['action_unavailable', 'controller_status_unknown', 'joint_states_stale'],
        ),
    ],
)
def test_not_ready(observations: Observations, expected: list[str]) -> None:
    assert codes(observations) == expected


def test_old_status_is_not_trusted_even_if_active() -> None:
    # An old 'active' answer says nothing about the controller now.
    assert codes(Observations(True, 'active', 5.0, 0.01)) == ['controller_status_unknown']


def test_messages_name_the_controller() -> None:
    issues = assess(Observations(True, 'inactive', 0.2, 0.01), 'gripper_controller', LIMITS)
    assert str(issues[0]) == 'gripper_controller is inactive, not active (controller_inactive)'

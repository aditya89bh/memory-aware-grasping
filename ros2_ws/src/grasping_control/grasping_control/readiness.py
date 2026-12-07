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
Readiness of a gripper controller to execute commands.

The gateway accepts a goal only if the gripper is ready:

- the controller's action server is available,
- controller_manager reported the gripper controller as ``active`` recently
  (the status is polled; a missing or old answer is not trusted), and
- joint states arrived recently (the hardware and the state broadcaster are
  running).

Ages are measured on a monotonic clock (wall time), independent of
simulation time. This module has no ROS dependency; the gateway collects the
observations.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ReadinessIssue:
    """One reason why the gripper is not ready."""

    code: str
    message: str

    def __str__(self) -> str:
        """Return ``message (code)``."""
        return f'{self.message} ({self.code})'


@dataclass(frozen=True)
class Observations:
    """What the gateway last observed; ages in seconds, None if never observed."""

    action_server_ready: bool
    controller_state: str | None  # from list_controllers; None if not listed
    controller_status_age: float | None  # age of the last list_controllers answer
    joint_state_age: float | None  # age of the last /joint_states message


@dataclass(frozen=True)
class ReadinessLimits:
    """How old observations may be before they are not trusted."""

    controller_status_timeout: float = 1.0  # s
    joint_state_timeout: float = 0.5  # s


def assess(
    observations: Observations, controller: str, limits: ReadinessLimits
) -> list[ReadinessIssue]:
    """Return every reason the gripper is not ready (empty if ready)."""
    issues = []
    if not observations.action_server_ready:
        issues.append(
            ReadinessIssue('action_unavailable', f'{controller} action server is not available')
        )
    age = observations.controller_status_age
    if age is None or age > limits.controller_status_timeout:
        issues.append(
            ReadinessIssue(
                'controller_status_unknown',
                'no recent answer from controller_manager'
                + ('' if age is None else f' (last {age:.2f} s ago)'),
            )
        )
    elif observations.controller_state is None:
        issues.append(ReadinessIssue('controller_missing', f'{controller} is not loaded'))
    elif observations.controller_state != 'active':
        issues.append(
            ReadinessIssue(
                'controller_inactive',
                f'{controller} is {observations.controller_state}, not active',
            )
        )
    age = observations.joint_state_age
    if age is None or age > limits.joint_state_timeout:
        issues.append(
            ReadinessIssue(
                'joint_states_stale',
                'no joint states received' if age is None else f'last joint state {age:.2f} s ago',
            )
        )
    return issues

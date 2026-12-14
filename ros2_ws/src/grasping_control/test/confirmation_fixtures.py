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
SYNTHETIC confirmations for the memory tests (05A).

Every confirmation built here is a clearly labelled test fixture
(``synthetic=True``, its note says so). They exercise the confirmation
mechanism; they are not observations of any trial's physical outcome,
are never evaluator labels and are not evidence of anything.
"""

from __future__ import annotations

from dataclasses import replace

from grasping_control.memory.confirmation import (
    Authentication,
    Confirmation,
    ConfirmationKind,
    ConfirmedOutcome,
    GraspCausality,
    OutcomeCriterion,
)
from grasping_control.memory.evidence import Reliability
from grasping_control.memory.experience import Experience

SYNTHETIC_NOTE = 'synthetic test fixture; not an observation of the trial'
HELD = OutcomeCriterion(
    'held_through_transfer',
    'object_retention',
    'the object stayed in the gripper while the arm moved it (synthetic fixture)',
)


def synthetic_confirmation(
    experience: Experience,
    outcome: ConfirmedOutcome = ConfirmedOutcome.SUCCESS,
    delay_s: float = 30.0,
    **changes: object,
) -> Confirmation:
    """Return a synthetic operator confirmation of ``experience``, ``delay_s`` after it."""
    finished = experience.execution.finished_at or experience.recorded_at
    confirmation = Confirmation(
        trial_ref=experience.trial_ref,
        experience_id=experience.experience_id,
        kind=ConfirmationKind.OPERATOR,
        source_id='operator:test_station',
        authentication=Authentication.CONFIGURED,
        criterion=HELD,
        outcome=outcome,
        grasp_causality=GraspCausality.ESTABLISHED,
        reliability=Reliability.DIRECT,
        observed_at=finished + delay_s / 2.0,
        received_at=finished + delay_s,
        synthetic=True,
        note=SYNTHETIC_NOTE,
    )
    return replace(confirmation, **changes)  # type: ignore[arg-type]

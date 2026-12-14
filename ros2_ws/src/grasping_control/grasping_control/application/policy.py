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
The common interface of grasp controller policies (04B C12).

A policy runs one grasp trial on a gripper session for a declared task
context and returns a ``PolicyTrial``: the application's ``GraspRecord``
with the evidence it was classified from. Every policy uses the same
session, gateway, observations and outcome classifier; they differ only
in how they choose commands:

==============  ===========================================================
kind            behaviour
==============  ===========================================================
conventional    fixed, frozen profiles; nothing changes during a trial
                (grasping_control.application.conventional)
adaptive        bounded, rule-based changes during a trial from the
                trial's own current observations only
                (grasping_control.application.adaptive)
memory_aware    the adaptive controller, unchanged, whose *initial*
                parameters a pre-grasp memory decision may replace by a
                tuple an earlier confirmed successful trial ran; otherwise
                exactly the frozen adaptive controller (05A C19,
                grasping_control.application.memory_aware)
==============  ===========================================================

No policy reads simulator ground truth or the evaluator's records. Only
the memory-aware policy reads earlier trials, and only through the advice
it is given before the grasp (``PolicyDescription.uses_memory``); the
conventional and adaptive policies never do.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

from grasping_control.application.evidence import Evidence
from grasping_control.application.records import GraspRecord, ObservationSnapshot
from grasping_control.application.selection import Selection, TaskContext

CONVENTIONAL = 'conventional'
ADAPTIVE = 'adaptive'
MEMORY_AWARE = 'memory_aware'
IMPLEMENTED = (CONVENTIONAL, ADAPTIVE, MEMORY_AWARE)
KINDS = (*IMPLEMENTED, MEMORY_AWARE)


@dataclass(frozen=True)
class PolicyDescription:
    """What a policy is: its kind and the configuration it runs with."""

    kind: str
    config_schema: str
    config_version: str
    config_status: str
    config_sha256: str
    adapts_within_trial: bool
    uses_memory: bool = False

    def __post_init__(self) -> None:
        """Accept implemented kinds only; only the memory-aware policy uses memory."""
        if self.kind not in IMPLEMENTED:
            raise ValueError(f'policy kind {self.kind!r} is not implemented ({IMPLEMENTED})')
        if self.uses_memory != (self.kind == MEMORY_AWARE):
            raise ValueError('exactly the memory-aware policy uses experience memory')

    def to_record(self) -> dict[str, object]:
        """Return a JSON-compatible description."""
        return {
            'kind': self.kind,
            'config_schema': self.config_schema,
            'config_version': self.config_version,
            'config_status': self.config_status,
            'config_sha256': self.config_sha256,
            'adapts_within_trial': self.adapts_within_trial,
            'uses_memory': self.uses_memory,
        }


class PolicyTrial(Protocol):
    """A finished trial of any policy."""

    @property
    def record(self) -> GraspRecord:
        """Return the application's record of the trial."""
        ...

    @property
    def selection(self) -> Selection | None:
        """Return how the initial parameters were selected, if they were."""
        ...

    @property
    def snapshots(self) -> Sequence[ObservationSnapshot]:
        """Return the observations sampled after the grasp."""
        ...

    @property
    def evidence(self) -> Sequence[Evidence]:
        """Return what the outcome was classified from."""
        ...

    def policy_record(self) -> Mapping[str, object]:
        """Return the policy's own execution record (JSON-compatible)."""
        ...


class GraspPolicy(Protocol):
    """A grasp controller: runs one trial per call, never raises for a failed step."""

    def describe(self) -> PolicyDescription:
        """Return the policy's kind and configuration provenance."""
        ...

    def run(self, context: TaskContext) -> PolicyTrial:
        """Run one trial for ``context``."""
        ...

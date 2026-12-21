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
The memory advisor: the memory side of the memory-aware controller (05A C19).

``MemoryAdvisor.advise`` turns what a task declares, before its grasp,
into a ``recommendation`` (the whole decision of C08-C17) and returns it
as advice the controller can use (``application.memory_aware.Advice``,
satisfied structurally: the memory never imports a controller).

The query is built from the task's declarations exactly as a stored
experience's context is (``conversion.pre_grasp_context``), on the
hardware the frozen adaptive configuration runs, at the decision time
(the wall clock when the advice is asked for). The baseline is the
frozen adaptive configuration's parameters for the declared category.

Each decision has a reference, ``mdec-`` and the first 32 hex digits of
the SHA-256 of its canonical record, so the trial and its experience can
name the decision that chose their initial parameters.

With a decision log (``DecisionLog``; the SQLite store, C20), every
decision, a fallback included, is recorded *before* the advice is
returned. If it cannot be recorded the advisor raises, and the
memory-aware controller falls back to the frozen baseline: no trial runs
on a memory decision that is not in the audit trail.

With a schema 3 selection configuration and a policy carrying the
holding-effort evidence index (06B step 3), the advisor also runs the
separate holding-effort decision (``hold.decide_hold``) over the hold
sources it was given. The two decisions are merged: the initial
parameters are the recommended observed tuple (or the baseline's), and
the holding effort is the hold decision's level (or, when it abstains,
the baseline's). The advice comes from memory if either effort differs
from the baseline; each effort's source and every abstention reason are
recorded (``effort_sources``, ``hold``); the record's ``source`` is the
merged advice's and ``initial_decision_source`` the initial-effort
decision's.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
import hashlib
import json
import time
from typing import Protocol

from grasping_control.application.selection import TaskContext
from grasping_control.memory.compatibility import CompatibilityRules
from grasping_control.memory.context import ContextValue
from grasping_control.memory.conversion import pre_grasp_context
from grasping_control.memory.eligibility_policy import EligibilityPolicy
from grasping_control.memory.history import HistorySource
from grasping_control.memory.hold import decide_hold, HoldDecision, HoldSource
from grasping_control.memory.parameters import Baseline, FrozenConfig, hardware_of, ParameterTuple
from grasping_control.memory.recommendation import MEMORY, recommend, Recommendation
from grasping_control.memory.scoring import GraspQuery
from grasping_control.memory.selection_config import SelectionConfig

ADVISOR_VERSION = 'memory-advisor/1'


class DecisionLog(Protocol):
    """Where decisions are recorded (the SQLite store's audit trail)."""

    def record_decision(self, record: Mapping[str, object]) -> bool:
        """Store a decision's audit record; return whether it was new."""
        ...


@dataclass(frozen=True)
class MemoryAdvice:
    """A recorded recommendation, as advice for the memory-aware controller."""

    recommendation: Recommendation
    trial_id: str
    decision_ref: str
    hold: HoldDecision | None = None  # the separate holding-effort decision, if any

    @property
    def source(self) -> str:
        """Return ``memory`` if either effort comes from memory, else ``adaptive_frozen``."""
        if self.recommendation.source == MEMORY or (self.hold is not None and self.hold.changes):
            return MEMORY
        return self.recommendation.source

    @property
    def parameters(self) -> ParameterTuple | None:
        """Return the parameters to run (None: the frozen baseline)."""
        if self.source != MEMORY:
            return None
        return _merged(self.recommendation, self.hold)

    def record(self) -> dict[str, object]:
        """Return the JSON-compatible audit entry of the decision."""
        return {
            **_body(self.recommendation, self.trial_id, self.hold),
            'decision_ref': self.decision_ref,
        }


class MemoryAdvisor:
    """Recommends initial parameters for one gripper and backend from memory."""

    def __init__(
        self,
        source: HistorySource,
        selection: SelectionConfig,
        frozen: FrozenConfig,
        gripper: str,
        backend: str,
        environment: Mapping[str, ContextValue] | None = None,
        rules: CompatibilityRules | None = None,
        clock: Callable[[], float] = time.time,
        log: DecisionLog | None = None,
        policy: EligibilityPolicy | None = None,
        hold_sources: Sequence[HoldSource] = (),
    ) -> None:
        """
        Bind the history, the configurations and the hardware.

        ``environment`` is what the deployment declares (for example
        ``execution``), as given to the experience recorder; ``log``
        records every decision before it is used; ``policy`` is the eligibility
        policy when not memory-eligibility/1 (05F C11); ``hold_sources``
        are the frozen histories of the holding-effort decision (06B step 3),
        used only with a schema 3 selection and a policy with a hold index.
        """
        self.source = source
        self.selection = selection
        self.policy = policy
        self.frozen = frozen
        self.hardware = hardware_of(frozen, gripper, backend)
        self.environment = dict(environment or {})
        self.rules = rules
        self._clock = clock
        self.log = log
        self.hold_sources = tuple(hold_sources)

    def advise(self, context: TaskContext) -> MemoryAdvice:
        """Return the recorded recommendation for the trial ``context`` declares."""
        objects, environment = pre_grasp_context(
            context.to_record(), context.declarations(), self.environment
        )
        query = GraspQuery(self.hardware, objects, environment, self._clock())
        baseline = Baseline.of(
            self.frozen,
            self.hardware.gripper_id,
            self.hardware.backend_id,
            context.object_category,
        )
        result = recommend(self.source, query, baseline, self.selection, self.rules, self.policy)
        hold = None
        if self.selection.hold is not None:
            if self.policy is None or self.policy.hold is None:
                raise ValueError('a holding-effort rule needs a policy with a hold index')
            hold = decide_hold(
                self.hold_sources, query, baseline, self.selection, self.policy.hold, self.rules
            )
        body = _body(result, context.trial_id, hold)
        digest = hashlib.sha256(
            json.dumps(body, sort_keys=True, separators=(',', ':')).encode('utf-8')
        ).hexdigest()
        advice = MemoryAdvice(result, context.trial_id, 'mdec-' + digest[:32], hold)
        if self.log is not None:
            self.log.record_decision(advice.record())
        return advice


def _merged(recommendation: Recommendation, hold: HoldDecision | None) -> ParameterTuple:
    """Return the initial decision's tuple with the holding effort the hold decision set."""
    chosen = (
        recommendation.parameters
        if recommendation.source == MEMORY
        else recommendation.baseline.parameters
    )
    if hold is None:
        return chosen
    level = (
        hold.hold_effort if hold.recommended else recommendation.baseline.parameters.hold_effort
    )
    return replace(chosen, hold_effort=level)


def _body(
    recommendation: Recommendation, trial_id: str, hold: HoldDecision | None = None
) -> dict[str, object]:
    body: dict[str, object] = {
        'advisor': ADVISOR_VERSION,
        'trial_id': trial_id,
        **recommendation.to_dict(),
    }
    if hold is None:
        return body
    merged = _merged(recommendation, hold)
    base = recommendation.baseline.parameters

    def origin(name: str) -> str:
        value, frozen = getattr(merged, name), getattr(base, name)
        same = value is None and frozen is None
        if value is not None and frozen is not None:
            same = abs(value - frozen) <= 1e-12
        return 'baseline' if same else 'memory'

    # The decision's source is the merged advice's (what the trial records as
    # its parameter source); the initial-effort decision's own is kept apart.
    body['initial_decision_source'] = recommendation.source
    hold_changes = hold.changes
    if recommendation.source == MEMORY or hold_changes:
        body['source'] = MEMORY
    body['hold'] = hold.to_dict()
    body['merged_parameters'] = merged.to_dict()
    body['effort_sources'] = {
        'initial_effort': origin('initial_effort'),
        'hold_effort': origin('hold_effort'),
    }
    return body

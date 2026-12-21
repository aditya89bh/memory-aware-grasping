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
The memory-aware grasp controller: an optional pre-grasp layer (05A C19).

The memory-aware policy *is* the frozen adaptive controller
(``AdaptiveController``), unchanged: the same session and gateway (the
command authority, which validates every command), the same rules, limits,
adjustment budget, deadlines and recovery. Before the grasp, and only
then, an ``Advisor`` may recommend initial parameters: a tuple an earlier
confirmed successful trial actually ran (grasping_control.memory,
``recommendation``). This module never reads the memory itself; it is
given the advice.

==========================  ==================================================
advice                      the trial runs
==========================  ==================================================
no advisor (memory off)     the frozen adaptive controller, unchanged
the baseline (fallback),    the frozen adaptive controller, unchanged: the
an advisor error, or a      same commands and decisions as the adaptive
tuple this layer refuses    policy for the same observations
a recommended tuple         an adaptive controller whose initial parameters
                            (opening, approach speed, closing speed, initial
                            effort, target holding effort) are the tuple's;
                            everything else from the frozen configuration
==========================  ==================================================

This layer checks a recommended tuple again before use (defence in
depth): the controller must exist, the units must be the configuration's
and the initial and holding efforts must lie within its effort range;
otherwise it falls back. The trial records the advice, its source
(``memory`` or ``adaptive_frozen``) and the decision reference, and the
memory-aware execution record wraps the adaptive one unchanged.

Effort authority (06B C05): a recommended tuple sets both the initial
effort (the closing command's effort limit) and the target holding effort
(the target of the adaptive controller's existing contact-confirmed hold
rule). The holding effort is reached only through that rule: bounded
steps through the gateway's adjustment service, at the frozen
``max_step``, ``min_interval_s``, ``max_adjustments`` and
``adjustment_deadline_s``; a refused or unanswered adjustment stops the
rule exactly as in the adaptive controller, and nothing is retried,
released or re-grasped. Record schema ``memory-aware-execution-record/2``
adds ``effort_authority``: for each effort, the frozen baseline value,
the value the trial ran and where it came from (``memory`` or
``baseline``). Everything else in the record is as in schema 1.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Protocol

from grasping_control.application.adaptive import AdaptiveController, AdaptiveTrial
from grasping_control.application.adaptive_config import (
    AdaptiveConfig,
    AdaptiveParameters,
    DEFAULT_CATEGORY,
)
from grasping_control.application.evidence import Evidence
from grasping_control.application.policy import MEMORY_AWARE, PolicyDescription
from grasping_control.application.records import GraspRecord, ObservationSnapshot
from grasping_control.application.selection import Selection, TaskContext
from grasping_control.application.session import GripperSession

RECORD_SCHEMA = 'memory-aware-execution-record/2'
EFFORTS = ('initial_effort', 'hold_effort')
MEMORY, BASELINE = 'memory', 'adaptive_frozen'


class InitialParameters(Protocol):
    """Recommended initial parameters in the gripper's native units."""

    @property
    def open_aperture_m(self) -> float | None:
        """Return the opening before closing."""
        ...

    @property
    def approach_speed(self) -> float | None:
        """Return the free-motion closing speed."""
        ...

    @property
    def contact_speed(self) -> float | None:
        """Return the closing speed up to contact."""
        ...

    @property
    def initial_effort(self) -> float | None:
        """Return the effort limit up to contact."""
        ...

    @property
    def hold_effort(self) -> float | None:
        """Return the target holding effort."""
        ...

    @property
    def effort_unit(self) -> str:
        """Return the effort unit."""
        ...

    @property
    def speed_unit(self) -> str:
        """Return the speed unit."""
        ...


class Advice(Protocol):
    """A pre-grasp decision about the initial parameters."""

    @property
    def source(self) -> str:
        """Return ``memory`` or ``adaptive_frozen``."""
        ...

    @property
    def decision_ref(self) -> str | None:
        """Return the recorded decision's reference."""
        ...

    @property
    def parameters(self) -> InitialParameters | None:
        """Return the recommended tuple (None: the frozen baseline)."""
        ...

    def record(self) -> Mapping[str, object]:
        """Return the JSON-compatible audit entry of the decision."""
        ...


class Advisor(Protocol):
    """Decides, before the grasp, which initial parameters a trial uses."""

    def advise(self, context: TaskContext) -> Advice:
        """Return the advice for the trial ``context`` declares."""
        ...


@dataclass(frozen=True)
class Fallback:
    """Advice to run the frozen adaptive baseline, and why."""

    reason: str
    decision: Mapping[str, object] | None = None  # the advisor's decision, if any
    source: str = BASELINE
    decision_ref: str | None = None
    parameters: InitialParameters | None = None

    def record(self) -> Mapping[str, object]:
        """Return the audit record."""
        return {'source': BASELINE, 'fallback': self.reason, 'decision': self.decision}


@dataclass(frozen=True)
class MemoryAwareTrial:
    """A finished memory-aware trial (a PolicyTrial) around its adaptive trial."""

    adaptive: AdaptiveTrial
    record: GraspRecord
    description: PolicyDescription
    advice: Advice
    source: str  # memory or adaptive_frozen: where the initial parameters came from
    # effort -> {baseline, executed, unit, source} (06B C05)
    efforts: Mapping[str, Mapping[str, object]] = field(default_factory=dict)

    @property
    def selection(self) -> Selection | None:
        """Return the profile choice; none, the adaptive configuration applies."""
        return self.adaptive.selection

    @property
    def snapshots(self) -> Sequence[ObservationSnapshot]:
        """Return the observations sampled after the grasp."""
        return self.adaptive.snapshots

    @property
    def evidence(self) -> Sequence[Evidence]:
        """Return what the outcome was classified from."""
        return self.adaptive.evidence

    def policy_record(self) -> dict[str, object]:
        """Return the adaptive execution record, with the memory decision."""
        adaptive = self.adaptive.policy_record()
        return {
            **adaptive,
            'kind': MEMORY_AWARE,
            'schema': RECORD_SCHEMA,
            'adaptive_schema': adaptive['schema'],
            'description': self.description.to_record(),
            'parameter_selection': {
                'source': self.source,
                'decision_ref': self.advice.decision_ref if self.source == MEMORY else None,
            },
            'memory_decision': dict(self.advice.record()),
            'effort_authority': {k: dict(v) for k, v in self.efforts.items()},
        }


class MemoryAwareController:
    """Runs memory-aware trials: the adaptive controller with optional advice."""

    def __init__(self, adaptive: AdaptiveController, advisor: Advisor | None = None) -> None:
        """Bind the frozen adaptive controller and the advisor (None: memory off)."""
        self.adaptive = adaptive
        self.advisor = advisor

    @property
    def session(self) -> GripperSession:
        """Return the gripper session the trials run on."""
        return self.adaptive.session

    def describe(self) -> PolicyDescription:
        """Return the policy's kind and the adaptive configuration's provenance."""
        config = self.adaptive.config
        return PolicyDescription(
            MEMORY_AWARE,
            config.schema,
            config.version,
            config.status,
            config.sha256,
            adapts_within_trial=True,
            uses_memory=True,
        )

    def run(self, context: TaskContext) -> MemoryAwareTrial:
        """Run one trial for ``context``; never raises for a refused or failed step."""
        advice = self._advice(context)
        controller, source = self.adaptive, BASELINE
        if advice.parameters is not None:
            config = self._override(context, advice.parameters)
            if isinstance(config, str):
                advice = Fallback(f'recommended tuple refused: {config}', dict(advice.record()))
            else:
                controller, source = self.adaptive.with_config(config), MEMORY
        trial = controller.run(context)
        description = self.describe()
        provenance = {
            **trial.record.provenance,
            'policy': MEMORY_AWARE,
            'parameter_source': source,
            'memory_decision_ref': (advice.decision_ref or '') if source == MEMORY else '',
        }
        record = replace(trial.record, provenance=provenance)
        efforts = self._efforts(controller.config)
        return MemoryAwareTrial(trial, record, description, advice, source, efforts)

    def _efforts(self, ran: AdaptiveConfig) -> dict[str, dict[str, object]]:
        """Return, per effort, the frozen value, the value run and its source."""
        session = self.adaptive.session.get_capabilities()
        try:
            frozen = self.adaptive.config.parameters(session.gripper_id, session.backend_id)
            used = ran.parameters(session.gripper_id, session.backend_id)
        except KeyError:
            return {}
        values = {
            'initial_effort': (frozen.contact_effort, used.contact_effort),
            'hold_effort': (frozen.hold_effort, used.hold_effort),
        }
        return {
            name: {
                'baseline': base.value,
                'executed': run.value,
                'unit': run.unit,
                'source': 'memory' if abs(run.value - base.value) > 1e-12 else 'baseline',
            }
            for name, (base, run) in values.items()
        }

    def _advice(self, context: TaskContext) -> Advice:
        if self.advisor is None:
            return Fallback('memory disabled')
        try:
            return self.advisor.advise(context)
        except Exception as error:
            return Fallback(f'advisor failed: {type(error).__name__}: {error}')

    def _override(self, context: TaskContext, tuple_: InitialParameters) -> AdaptiveConfig | str:
        """Return the configuration running ``tuple_``, or why it is refused."""
        session = self.adaptive.session.get_capabilities()
        config = self.adaptive.config
        try:
            frozen = config.parameters(session.gripper_id, session.backend_id)
        except KeyError as error:
            return str(error)
        if tuple_.effort_unit != frozen.contact_effort.unit:
            return f'effort unit {tuple_.effort_unit} is not {frozen.contact_effort.unit}'
        if tuple_.speed_unit != frozen.contact_speed.unit:
            return f'speed unit {tuple_.speed_unit} is not {frozen.contact_speed.unit}'
        values = {
            'open_aperture_m': tuple_.open_aperture_m,
            'approach_speed': tuple_.approach_speed,
            'contact_speed': tuple_.contact_speed,
            'initial_effort': tuple_.initial_effort,
            'hold_effort': tuple_.hold_effort,
        }
        missing = [name for name, value in values.items() if value is None]
        if missing:
            return f'missing {missing}'
        for name in ('initial_effort', 'hold_effort'):
            value = values[name]
            assert value is not None
            if not frozen.effort_min <= value <= frozen.effort_max:
                return (
                    f'{name} {value:g} outside the effort range '
                    f'[{frozen.effort_min:g}, {frozen.effort_max:g}]'
                )
        parameters = _with_initial(frozen, context.object_category, values)
        controllers = dict(config.controllers)
        controllers[frozen.gripper, frozen.backend] = parameters
        return replace(config, controllers=controllers)


def _with_initial(
    frozen: AdaptiveParameters, category: str | None, values: Mapping[str, float | None]
) -> AdaptiveParameters:
    """Return ``frozen`` with the initial parameters replaced (nothing else)."""

    def native(value: float | None) -> float:
        assert value is not None
        return value

    key = (
        category
        if category is not None and category in frozen.open_aperture_m
        else DEFAULT_CATEGORY
    )
    return replace(
        frozen,
        open_aperture_m={**frozen.open_aperture_m, key: native(values['open_aperture_m'])},
        approach_speed=replace(frozen.approach_speed, value=native(values['approach_speed'])),
        contact_speed=replace(frozen.contact_speed, value=native(values['contact_speed'])),
        contact_effort=replace(frozen.contact_effort, value=native(values['initial_effort'])),
        hold_effort=replace(frozen.hold_effort, value=native(values['hold_effort'])),
    )

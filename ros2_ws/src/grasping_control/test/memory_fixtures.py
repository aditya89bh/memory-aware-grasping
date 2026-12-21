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
Fixtures for the memory decision tests (05A C14-C18).

Every past trial here is a variant of a real application trial record
whose declared context and initial parameters are set by the test, and
every confirmation is SYNTHETIC (confirmation_fixtures). They exercise
the decision logic; they are not evidence that any parameter works.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace
import hashlib
from pathlib import Path

from confirmation_fixtures import synthetic_confirmation
from experience_fixtures import adaptive_experience
from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.memory.confirmation import Confirmation, ConfirmedOutcome
from grasping_control.memory.context import (
    ContextSource,
    ContextValue,
    environment_context,
    object_context,
)
from grasping_control.memory.experience import Experience, ParameterSet
from grasping_control.memory.history import finished_by, HistoricalTrial, HistorySnapshot
from grasping_control.memory.outcome import resolve
from grasping_control.memory.parameters import Baseline
from grasping_control.memory.retrieval import RetrievalResult, retrieve
from grasping_control.memory.scoring import GraspQuery
from grasping_control.memory.selection_config import load_selection_config
from grasping_control.memory.supervision import outcome_of, SupervisoryLabel
from test_adaptive_controller import CATALOG, CONFIG

FROZEN = load_adaptive_config(CATALOG, CONFIG / 'adaptive_controllers.yaml', CONFIG)
SELECTION = load_selection_config(Path(CONFIG) / 'memory_selection.yaml')
D = ContextSource.DECLARED
SUCCESS, FAILURE = ConfirmedOutcome.SUCCESS, ConfirmedOutcome.FAILURE
OBJECT = {
    'category': ContextValue(D, 'medium'),
    'shape': ContextValue(D, 'cylinder'),
    'grip_width_m': ContextValue(D, 0.04, 'm'),
    'mass_kg': ContextValue(D, 0.25, 'kg'),
    'material': ContextValue(D, 'abs_plastic'),
    'friction': ContextValue(D, 0.5, '1', 'abs on silicone finger pads'),
}
ENVIRONMENT = {
    'expected_load_n': ContextValue(D, 10.0, 'N'),
    'expected_load_direction': ContextValue(D, 'down'),
}
BASES = {g: adaptive_experience(g) for g in ('franka_hand', 'robotiq_2f85')}


def baseline(gripper: str = 'franka_hand') -> Baseline:
    """Return the frozen adaptive baseline for a declared 'medium' object."""
    return Baseline.of(FROZEN, gripper, 'trajectory', 'medium')


def decision_time(gripper: str = 'franka_hand') -> float:
    """Return a decision time well after every fixture trial."""
    return BASES[gripper].recorded_at + 30 * 86400.0


def query(gripper: str = 'franka_hand', **objects: ContextValue | None) -> GraspQuery:
    """Return a pre-grasp query declaring the fixture object (with changes)."""
    values = {**OBJECT, **objects}
    return GraspQuery(
        BASES[gripper].hardware,
        object_context(**{k: v for k, v in values.items() if v is not None}),
        environment_context(**ENVIRONMENT),
        decision_time(gripper),
    )


def trial(
    number: int,
    gripper: str = 'franka_hand',
    objects: dict[str, ContextValue | None] | None = None,
    **parameters: float | None,
) -> Experience:
    """Return a past trial with the fixture declarations and the baseline's parameters."""
    base = BASES[gripper]
    frozen = baseline(gripper).parameters
    values = {
        'open_aperture_m': frozen.open_aperture_m,
        'approach_speed': frozen.approach_speed,
        'approach_until_margin_m': frozen.approach_until_margin_m,
        'contact_speed': frozen.contact_speed,
        'effort': frozen.initial_effort,
        'hold_effort': frozen.hold_effort,
    }
    values.update(parameters)
    changed: dict[str, ContextValue | None] = {**OBJECT, **(objects or {})}
    declared = {k: v for k, v in changed.items() if v is not None}
    started = base.recorded_at + 60.0 * number
    return replace(
        base,
        experience_id=f'exp-{number:032x}',
        trial_ref=f'trial-{number:024x}',
        recorded_at=started,
        object_context=object_context(
            **declared, contact_aperture_m=base.object_context.get('contact_aperture_m')
        ),
        environment_context=environment_context(
            **ENVIRONMENT, execution=base.environment_context.get('execution')
        ),
        initial_parameters=ParameterSet(**values),
        execution=replace(base.execution, started_at=started, finished_at=started + 2.0),
        provenance=replace(
            base.provenance,
            values={**base.provenance.values, 'source_sha256': f'{number:064x}'},
        ),
    )


def confirmed(experience: Experience, *outcomes: ConfirmedOutcome) -> tuple[Confirmation, ...]:
    """Return synthetic direct confirmations, one per outcome, by distinct operators."""
    return tuple(
        synthetic_confirmation(experience, outcome, source_id=f'operator:station_{n}')
        for n, outcome in enumerate(outcomes)
    )


def history(
    entries: Sequence[tuple[Experience, Sequence[Confirmation]]], gripper: str = 'franka_hand'
) -> HistorySnapshot:
    """Return an as-of history of ``entries`` (experience, its confirmations)."""
    return HistorySnapshot(
        decision_time(gripper),
        None,
        tuple(
            HistoricalTrial(e, e.recorded_at + 3.0, tuple(c), resolve(e, list(c)))
            for e, c in entries
        ),
    )


def retrieved(
    entries: Sequence[tuple[Experience, Sequence[Confirmation]]],
    gripper: str = 'franka_hand',
    the_query: GraspQuery | None = None,
) -> RetrievalResult:
    """Return the retrieval of ``entries`` for the fixture query."""
    return retrieve(the_query or query(gripper), history(entries, gripper), SELECTION)


def supervisory(
    experience: Experience,
    classification: str = 'retained',
    generated_at: float | None = None,
) -> SupervisoryLabel:
    """Return an offline supervisory label of ``experience`` (criterion v2 ``classification``)."""
    outcome, reason = outcome_of(classification)
    return SupervisoryLabel(
        experience_id=experience.experience_id,
        trial_ref=experience.trial_ref,
        trial_record_sha256=str(experience.provenance['source_sha256']),
        evaluation_sha256=hashlib.sha256(
            f'{experience.experience_id}:{classification}'.encode()
        ).hexdigest(),
        application_outcome=experience.outcome.label.value,
        supervisory_outcome=outcome,
        reference_classification=classification,
        evaluation_valid=outcome is not None,
        invalid_reason=reason,
        criterion_version='evaluator-retention/2',
        generated_at=finished_by(experience) + 60.0 if generated_at is None else generated_at,
        provenance={'labelling_config_version': 'test'},
    )

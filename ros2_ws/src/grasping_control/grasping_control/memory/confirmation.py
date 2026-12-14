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
The outcome confirmation contract (05A C05), ``outcome-confirmation/1``.

A confirmation is a statement, made after a trial by someone other than the
grasp policy, about the trial's **physical** outcome: whether the object
was retained. It links to the original trial (``trial_ref`` and
``experience_id``) and arrives later than the trial, possibly much later.
Two kinds exist and are kept independent:

- ``task_level``: a downstream task (for example a pick-and-place monitor)
  reports whether its own physical criterion was met;
- ``operator``: a person reports what they observed.

Each confirmation states:

- its **source** (``source_id``) and how the source is known
  (``authentication``: ``authenticated``, or ``configured`` for a source
  explicitly listed in the deployment's configuration). Whether the
  source is *authorised* is decided by the store's confirmation policy
  (C06), not by the confirmation;
- the **criterion** it applied (``OutcomeCriterion``): what physical
  quantity it establishes (``object_retention`` or ``object_placement``).
  A criterion that only acknowledges command execution (the gripper
  closed, a command succeeded) is refused: command execution is not a
  physical outcome;
- the **outcome** (success or failure) and whether the grasp's **causal**
  role is established. A task-level failure whose cause may lie outside
  the grasp (``grasp_causality='ambiguous'``) leaves the grasp outcome
  UNKNOWN (``grasp_outcome``);
- its **reliability**: ``direct`` (the source observed the physical
  outcome) or ``indirect`` (it inferred it); a confirmation with no
  evidence at all is not a confirmation;
- **observation time** (when the outcome was observed) and **arrival
  time** (when the confirmation reached the application), both wall
  clock; arrival is never before observation;
- whether it is **synthetic** (a clearly labelled test fixture). Synthetic
  confirmations verify functionality only; they are not evidence;
- optionally the confirmation it **amends** (C06): an amendment is a new
  record, never an overwrite.

The evaluator and the simulator are not confirmation sources: their
labels are evaluation data, and a confirmation naming them is refused.
The contract does not create evidence: it only carries it.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
import hashlib
import math
import re

from grasping_control.memory.evidence import OutcomeLabel, Reliability
from grasping_control.memory.experience import canonical_json

CONFIRMATION_SCHEMA = 'outcome-confirmation/1'
# The physical quantities a criterion may establish.
PHYSICAL_QUANTITIES = ('object_retention', 'object_placement')
# Criteria that only acknowledge command execution: never an outcome.
COMMAND_CRITERIA = (
    'command_acknowledged',
    'command_completed',
    'command_succeeded',
    'gripper_closed',
    'grasp_command_result',
    'stall_reached',
)
# Source prefixes that name evaluation data, never a confirmation source.
PRIVILEGED_SOURCES = ('evaluator', 'simulator', 'ground_truth', 'scenario')
_IDENTIFIER = re.compile(r'^[a-z][a-z0-9_]*(:[a-z0-9_.-]+)?$')


class ConfirmationError(ValueError):
    """A confirmation is malformed or claims more than a confirmation can."""


class ConfirmationKind(Enum):
    """Who confirms: a downstream task or an operator (kept independent)."""

    TASK_LEVEL = 'task_level'
    OPERATOR = 'operator'


class Authentication(Enum):
    """How the source is known to the application."""

    AUTHENTICATED = 'authenticated'  # e.g. a signed message
    CONFIGURED = 'configured'  # listed explicitly in the deployment's configuration


class ConfirmedOutcome(Enum):
    """What the source reports about the physical outcome."""

    SUCCESS = 'success'
    FAILURE = 'failure'


class GraspCausality(Enum):
    """Whether the reported outcome is attributable to the grasp."""

    ESTABLISHED = 'established'
    AMBIGUOUS = 'ambiguous'  # e.g. a task failed, possibly for another reason


@dataclass(frozen=True)
class OutcomeCriterion:
    """The physical criterion a confirmation applied."""

    identifier: str  # e.g. 'held_through_transfer'
    quantity: str  # one of PHYSICAL_QUANTITIES
    description: str  # what was checked, in words

    def __post_init__(self) -> None:
        """Require a physical quantity; refuse command-execution criteria."""
        if not _IDENTIFIER.match(self.identifier):
            raise ConfirmationError(f'criterion {self.identifier!r} is not an identifier')
        if self.identifier in COMMAND_CRITERIA:
            raise ConfirmationError(
                f'criterion {self.identifier!r} acknowledges command execution, '
                'not a physical outcome'
            )
        if self.quantity not in PHYSICAL_QUANTITIES:
            raise ConfirmationError(
                f'criterion quantity {self.quantity!r} is not one of {PHYSICAL_QUANTITIES}'
            )
        if not self.description.strip():
            raise ConfirmationError('a criterion describes what was checked')

    def to_dict(self) -> dict[str, str]:
        """Return the JSON-compatible form."""
        return {
            'identifier': self.identifier,
            'quantity': self.quantity,
            'description': self.description,
        }


@dataclass(frozen=True)
class Confirmation:
    """One delayed statement about a trial's physical outcome."""

    trial_ref: str
    experience_id: str
    kind: ConfirmationKind
    source_id: str  # e.g. 'operator:station_2', 'task:place_monitor'
    authentication: Authentication
    criterion: OutcomeCriterion
    outcome: ConfirmedOutcome
    grasp_causality: GraspCausality
    reliability: Reliability
    observed_at: float  # wall clock (s since the epoch): the outcome was observed
    received_at: float  # wall clock: the confirmation reached the application
    synthetic: bool  # a labelled test fixture, never evidence
    note: str = ''
    amends: str | None = None  # the confirmation id this one amends (C06)
    schema: str = CONFIRMATION_SCHEMA

    def __post_init__(self) -> None:
        """Check the references, source, reliability and times."""
        if self.schema != CONFIRMATION_SCHEMA:
            raise ConfirmationError(f'confirmation schema {self.schema!r} is not supported')
        if not self.trial_ref.startswith('trial-') or not self.experience_id.startswith('exp-'):
            raise ConfirmationError('a confirmation names its trial and experience')
        if not _IDENTIFIER.match(self.source_id):
            raise ConfirmationError(f'source {self.source_id!r} is not an identifier')
        if self.source_id.split(':')[0] in PRIVILEGED_SOURCES:
            raise ConfirmationError(
                f'{self.source_id!r} is evaluation data, not a confirmation source'
            )
        if self.reliability is Reliability.NONE:
            raise ConfirmationError('a confirmation without evidence is not a confirmation')
        for name in ('observed_at', 'received_at'):
            if not math.isfinite(getattr(self, name)):
                raise ConfirmationError(f'{name} must be finite')
        if self.received_at < self.observed_at:
            raise ConfirmationError('a confirmation cannot arrive before the observation')
        if self.synthetic and 'synthetic' not in self.note.lower():
            raise ConfirmationError('a synthetic confirmation says so in its note')
        if self.amends is not None and not self.amends.startswith('conf-'):
            raise ConfirmationError('an amendment names the confirmation it amends')

    @property
    def confirmation_id(self) -> str:
        """Return the identifier derived from the content (equal content: equal id)."""
        digest = hashlib.sha256(canonical_json(self.to_dict()).encode('utf-8')).hexdigest()
        return 'conf-' + digest[:32]

    def grasp_outcome(self) -> OutcomeLabel:
        """
        Return the grasp outcome this confirmation alone supports.

        SUCCESS or FAILURE only where the grasp's causal role is
        established; otherwise UNKNOWN.
        """
        if self.grasp_causality is not GraspCausality.ESTABLISHED:
            return OutcomeLabel.UNKNOWN
        return OutcomeLabel(self.outcome.value)

    def to_dict(self) -> dict[str, object]:
        """Return the JSON-compatible form."""
        return {
            'schema': self.schema,
            'trial_ref': self.trial_ref,
            'experience_id': self.experience_id,
            'kind': self.kind.value,
            'source_id': self.source_id,
            'authentication': self.authentication.value,
            'criterion': self.criterion.to_dict(),
            'outcome': self.outcome.value,
            'grasp_causality': self.grasp_causality.value,
            'reliability': self.reliability.value,
            'observed_at': self.observed_at,
            'received_at': self.received_at,
            'synthetic': self.synthetic,
            'note': self.note,
            'amends': self.amends,
        }

    def canonical_json(self) -> str:
        """Return the canonical JSON form."""
        return canonical_json(self.to_dict())


CONFIRMATION_FIELDS = (
    'schema',
    'trial_ref',
    'experience_id',
    'kind',
    'source_id',
    'authentication',
    'criterion',
    'outcome',
    'grasp_causality',
    'reliability',
    'observed_at',
    'received_at',
    'synthetic',
    'note',
    'amends',
)


def confirmation_from_dict(data: Mapping[str, object]) -> Confirmation:
    """Return the confirmation of its JSON form; every field is required."""
    if not isinstance(data, Mapping):
        raise ConfirmationError('a confirmation is a mapping')
    if data.get('schema') != CONFIRMATION_SCHEMA:
        raise ConfirmationError(f'confirmation schema {data.get("schema")!r} is not supported')
    missing = sorted(set(CONFIRMATION_FIELDS) - set(data))
    extra = sorted(set(data) - set(CONFIRMATION_FIELDS))
    if missing or extra:
        raise ConfirmationError(f'confirmation fields missing {missing}, unexpected {extra}')
    try:
        criterion = data['criterion']
        if not isinstance(criterion, Mapping):
            raise ConfirmationError('the criterion is a mapping')
        synthetic = data['synthetic']
        if not isinstance(synthetic, bool):
            raise ConfirmationError('synthetic is true or false')
        amends = data['amends']
        return Confirmation(
            trial_ref=str(data['trial_ref']),
            experience_id=str(data['experience_id']),
            kind=ConfirmationKind(data['kind']),
            source_id=str(data['source_id']),
            authentication=Authentication(data['authentication']),
            criterion=OutcomeCriterion(**{str(k): str(v) for k, v in criterion.items()}),
            outcome=ConfirmedOutcome(data['outcome']),
            grasp_causality=GraspCausality(data['grasp_causality']),
            reliability=Reliability(data['reliability']),
            observed_at=_number(data['observed_at'], 'observed_at'),
            received_at=_number(data['received_at'], 'received_at'),
            synthetic=synthetic,
            note=str(data['note']),
            amends=None if amends is None else str(amends),
        )
    except ConfirmationError:
        raise
    except (TypeError, ValueError) as error:
        raise ConfirmationError(f'malformed confirmation: {error}') from error


def _number(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfirmationError(f'{name} is a number')
    return float(value)


@dataclass(frozen=True)
class ConfirmationPolicy:
    """
    Which confirmation sources a deployment authorises (05A C06).

    ``operators`` and ``tasks`` list the authorised source ids of each kind;
    ``authentications`` the accepted ways a source is known. Synthetic
    fixtures are refused unless ``accept_synthetic`` (tests only). The
    default policy authorises no source: without explicit configuration,
    every confirmation is refused as unauthorised.
    """

    operators: frozenset[str] = frozenset()
    tasks: frozenset[str] = frozenset()
    authentications: frozenset[Authentication] = frozenset(
        {Authentication.AUTHENTICATED, Authentication.CONFIGURED}
    )
    accept_synthetic: bool = False
    version: str = 'confirmation-policy/1'

    def refusal(self, confirmation: Confirmation) -> str | None:
        """Return why ``confirmation`` is not authorised, or None."""
        sources = self.operators if confirmation.kind is ConfirmationKind.OPERATOR else self.tasks
        if confirmation.source_id not in sources:
            return f'{confirmation.kind.value} source {confirmation.source_id!r} is not authorised'
        if confirmation.authentication not in self.authentications:
            return f'authentication {confirmation.authentication.value!r} is not accepted'
        if confirmation.synthetic and not self.accept_synthetic:
            return 'synthetic confirmations are accepted only by a test policy'
        return None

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
Independent evaluation records of grasp trials (evaluator side).

Evaluation labels come from simulator ground truth (object displacement
under a load, contacts) and are **evaluator data**: application code never
imports this module or reads these records (checked by
grasping_control's observation boundary tests). Application records and
evaluation records are written separately and joined offline by trial id
only (``join_by_trial``), for experimental analysis.

Retention criterion (``RetentionCriteria``, fixed before experiments): with
the object's support removed and a downward load applied for
``window_s``, the object is *retained* if it moved at most
``max_displacement_m``, and *not retained* otherwise. Trials whose
measurements are missing are *unknown*.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import asdict, dataclass, field
from enum import Enum
import json
import math
from pathlib import Path

EVALUATION_RULE_VERSION = 'evaluator-retention/1'


class EvaluatorLabel(Enum):
    """Ground-truth retention label."""

    RETAINED = 'retained'
    NOT_RETAINED = 'not_retained'
    UNKNOWN = 'unknown'


@dataclass(frozen=True)
class RetentionCriteria:
    """When an object counts as retained (evaluator side)."""

    max_displacement_m: float = 0.005  # object movement allowed under the load
    window_s: float = 1.0  # s of simulated time with the load applied
    load_n: float = 5.0  # downward load on the object, N

    def __post_init__(self) -> None:
        """Require finite, positive values."""
        for name, value in asdict(self).items():
            if not (isinstance(value, float) and math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value!r}')


def label_retention(displacement_m: float | None, criteria: RetentionCriteria) -> EvaluatorLabel:
    """Return the retention label for an object displacement under load."""
    if displacement_m is None or not math.isfinite(displacement_m):
        return EvaluatorLabel.UNKNOWN
    if displacement_m <= criteria.max_displacement_m:
        return EvaluatorLabel.RETAINED
    return EvaluatorLabel.NOT_RETAINED


@dataclass(frozen=True)
class EvaluationRecord:
    """One trial as the evaluator saw it."""

    trial_id: str
    gripper: str
    backend: str
    object_name: str | None
    label: EvaluatorLabel
    criteria: RetentionCriteria
    measurements: Mapping[str, float | None] = field(default_factory=dict)
    rule_version: str = EVALUATION_RULE_VERSION
    source: str = 'evaluator'

    def __post_init__(self) -> None:
        """Require a trial id."""
        if not self.trial_id:
            raise ValueError('an evaluation record needs a trial id')

    def to_json(self) -> str:
        """Return the record as one JSON line."""
        data = asdict(self)
        data['label'] = self.label.value
        return json.dumps(data, sort_keys=True)


def write_evaluations(records: Iterable[EvaluationRecord], path: Path) -> None:
    """Write ``records`` as JSON lines (a file separate from application records)."""
    with path.open('w', encoding='utf-8') as stream:
        for record in records:
            stream.write(record.to_json() + '\n')


def join_by_trial(
    application: Iterable[Mapping[str, object]], evaluations: Iterable[EvaluationRecord]
) -> list[tuple[Mapping[str, object], EvaluationRecord | None]]:
    """
    Pair application records (as loaded from JSON) with evaluations by trial id.

    Offline analysis only. Raises ValueError if a trial id appears twice on
    either side. An application record without an evaluation is paired with
    None.
    """
    by_trial: dict[str, EvaluationRecord] = {}
    for record in evaluations:
        if record.trial_id in by_trial:
            raise ValueError(f'evaluation of {record.trial_id} appears twice')
        by_trial[record.trial_id] = record
    pairs: list[tuple[Mapping[str, object], EvaluationRecord | None]] = []
    seen: set[str] = set()
    for entry in application:
        trial = str(entry.get('trial_id', ''))
        if not trial or trial in seen:
            raise ValueError(f'application record with a missing or repeated trial id {trial!r}')
        seen.add(trial)
        pairs.append((entry, by_trial.get(trial)))
    return pairs

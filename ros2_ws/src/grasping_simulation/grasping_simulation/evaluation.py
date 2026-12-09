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
measurements are missing are *unknown*. Version 1 (``evaluator-retention/1``)
is kept unchanged for historical results.

Retention criterion v2 (``RetentionCriteriaV2``, ``classify_retention_v2``,
rule ``evaluator-retention/2``) follows the object through every phase of
the trial (rest, grasp, support removal, load, after the load) and gives one
of the ``RetentionClass`` classifications. Unlike v1, an object that fell
before the load (and so cannot move under a downward load because it lies
on the floor) is never retained. The thresholds and their justification are
in docs/architecture/experimental-methodology-hardening-results.md.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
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


EVALUATION_RULE_VERSION_V2 = 'evaluator-retention/2'
# v2 applied to records measured for v1, which lack the rest-motion, tilt
# and post-load phases: those checks are skipped, and the result says so.
EVALUATION_RULE_VERSION_V2_RETROSPECTIVE = 'evaluator-retention/2-retrospective'


class RetentionClass(Enum):
    """Evaluator classification of one trial (criterion v2)."""

    INVALID_PLACEMENT = 'invalid_placement'  # object not at rest where placed
    LOST_DURING_GRASP = 'lost_during_grasp'
    LOST_DURING_SUPPORT_REMOVAL = 'lost_during_support_removal'
    LOST_DURING_LOAD = 'lost_during_load'  # in the window or just after it
    EXCESSIVE_DISPLACEMENT = 'excessive_displacement'  # held, but moved too far
    RETAINED = 'retained'
    INVALID_EVALUATION = 'invalid_evaluation'  # missing, invalid or non-physical


# Measurement names (metres unless stated) of a v2 evaluation record.
PLACEMENT_ERROR = 'placement_error_m'  # rest pose from the commanded placement
PLACEMENT_TILT = 'placement_tilt_deg'  # rest orientation from the placed one
REST_MOTION = 'rest_motion_m'  # during the settle before the grasp
GRASP_DISPLACEMENT = 'grasp_displacement_m'  # rest to held (support in place)
REMOVAL_DISPLACEMENT = 'removal_displacement_m'  # held to just before the load
LOAD_DISPLACEMENT = 'load_displacement_m'  # over the load window (v1's measure)
POST_LOAD_DISPLACEMENT = 'post_load_displacement_m'  # load start to after the load
LOAD_APPLIED = 'load_applied'  # 1.0 if the simulator accepted the load
LOAD_WINDOW = 'load_window_s'  # measured window length, s
# Largest object speed (m/s) between the rest pose and the held pose, from
# consecutive evaluator samples. Checked when present: a speed no physical
# event of the trial can produce means the simulation itself failed.
GRASP_PEAK_SPEED = 'grasp_peak_speed_m_s'
# Largest excursion of a gripper joint beyond its range between the rest and
# the held pose, as a fraction of that range (simulator ground truth). The
# simulator's soft joint limits allow a little; fingers driven far past
# their limits (crossed, or opened beyond the hand) are a simulation failure.
GRASP_JOINT_EXCURSION = 'grasp_joint_excursion'
OPTIONAL_MEASUREMENTS = (GRASP_PEAK_SPEED, GRASP_JOINT_EXCURSION)

V2_MEASUREMENTS = (
    PLACEMENT_ERROR,
    PLACEMENT_TILT,
    REST_MOTION,
    GRASP_DISPLACEMENT,
    REMOVAL_DISPLACEMENT,
    LOAD_DISPLACEMENT,
    POST_LOAD_DISPLACEMENT,
    LOAD_APPLIED,
    LOAD_WINDOW,
)
# Those that criterion v1 records do not have.
NOT_IN_V1 = (PLACEMENT_TILT, REST_MOTION, POST_LOAD_DISPLACEMENT, LOAD_APPLIED)


@dataclass(frozen=True)
class RetentionCriteriaV2:
    """
    Thresholds of retention criterion v2 (evaluator side).

    An object is *retained* only if it was validly placed, was not lost in
    any phase and moved at most the phase's tolerance in each phase. A phase
    displacement above ``lost_displacement_m`` is a loss in that phase; one
    between the tolerance and that is *excessive displacement*.
    """

    max_placement_error_m: float = 0.001
    max_placement_tilt_deg: float = 2.0
    max_rest_motion_m: float = 0.0005
    max_grasp_displacement_m: float = 0.005
    max_removal_displacement_m: float = 0.005
    max_load_displacement_m: float = 0.005  # criterion v1's threshold
    lost_displacement_m: float = 0.05
    # Above this object speed during the grasp the trial is non-physical: an
    # object dropped from the highest grasp point reaches 1.8 m/s on the
    # floor, and the fingers close at most at 0.1 m/s (aperture).
    max_object_speed_m_s: float = 2.5
    # Above this joint excursion (fraction of the range) the trial is
    # non-physical: 03C's largest legitimate one (Franka fingers closing on
    # nothing after a capsule fell) was 0.63 mm of a 40 mm range (0.016).
    max_joint_excursion: float = 0.1
    window_s: float = 1.0
    min_window_fraction: float = 0.95  # of window_s, measured
    post_load_s: float = 0.5  # observed after the load ends
    load_n: float = 5.0

    def __post_init__(self) -> None:
        """Require finite, positive values and tolerances below the loss threshold."""
        for name, value in asdict(self).items():
            if not (isinstance(value, float) and math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be finite and positive, got {value!r}')
        if self.min_window_fraction > 1.0:
            raise ValueError('min_window_fraction must be at most 1')
        tolerances = (
            self.max_grasp_displacement_m,
            self.max_removal_displacement_m,
            self.max_load_displacement_m,
        )
        if max(tolerances) >= self.lost_displacement_m:
            raise ValueError('displacement tolerances must be below lost_displacement_m')


@dataclass(frozen=True)
class RetentionResult:
    """A v2 classification and why."""

    classification: RetentionClass
    reason: str
    skipped: tuple[str, ...] = ()  # checks not made (retrospective records)


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) and number >= 0.0 else None


def classify_retention_v2(
    measurements: Mapping[str, float | None],
    criteria: RetentionCriteriaV2,
    retrospective: bool = False,
) -> RetentionResult:
    """
    Classify one trial from its per-phase measurements (criterion v2).

    Checks in trial order, the first failing one deciding: the measurements
    and the physical validity of the simulation (invalid evaluation), the
    placement, then the grasp, support removal and
    load phases (lost above ``lost_displacement_m``), then the tolerances
    (excessive displacement). With ``retrospective`` (records measured for
    criterion v1), the measurements in ``NOT_IN_V1`` may be missing; the
    checks needing them are skipped and listed in the result. A missing
    ``OPTIONAL_MEASUREMENTS`` value skips its check, listed likewise.
    """
    skipped = tuple(name for name in NOT_IN_V1 if retrospective and measurements.get(name) is None)
    skipped += tuple(name for name in OPTIONAL_MEASUREMENTS if measurements.get(name) is None)
    values: dict[str, float] = {}
    for name in V2_MEASUREMENTS:
        if name in skipped:
            continue
        value = _finite(measurements.get(name))
        if value is None:
            return RetentionResult(
                RetentionClass.INVALID_EVALUATION, f'{name} missing or invalid', skipped
            )
        values[name] = value
    if LOAD_APPLIED in values and values[LOAD_APPLIED] < 1.0:
        return RetentionResult(RetentionClass.INVALID_EVALUATION, 'load not applied', skipped)
    if values[LOAD_WINDOW] < criteria.min_window_fraction * criteria.window_s:
        return RetentionResult(RetentionClass.INVALID_EVALUATION, 'load window too short', skipped)
    validity = (
        (GRASP_PEAK_SPEED, criteria.max_object_speed_m_s),
        (GRASP_JOINT_EXCURSION, criteria.max_joint_excursion),
    )
    for name, limit in validity:
        if measurements.get(name) is None:
            continue
        checked = _finite(measurements.get(name))
        if checked is None:
            return RetentionResult(RetentionClass.INVALID_EVALUATION, f'{name} invalid', skipped)
        if checked > limit:
            return RetentionResult(
                RetentionClass.INVALID_EVALUATION,
                f'non-physical simulation: {name} {checked:.6g} > {limit:.6g}',
                skipped,
            )

    def get(name: str) -> float | None:
        return values.get(name)

    placement = (
        (PLACEMENT_ERROR, criteria.max_placement_error_m),
        (PLACEMENT_TILT, criteria.max_placement_tilt_deg),
        (REST_MOTION, criteria.max_rest_motion_m),
    )
    for name, limit in placement:
        value = get(name)
        if value is not None and value > limit:
            return RetentionResult(
                RetentionClass.INVALID_PLACEMENT, f'{name} {value:.6g} > {limit:.6g}', skipped
            )
    phases = (
        (GRASP_DISPLACEMENT, RetentionClass.LOST_DURING_GRASP, criteria.max_grasp_displacement_m),
        (
            REMOVAL_DISPLACEMENT,
            RetentionClass.LOST_DURING_SUPPORT_REMOVAL,
            criteria.max_removal_displacement_m,
        ),
        (LOAD_DISPLACEMENT, RetentionClass.LOST_DURING_LOAD, criteria.max_load_displacement_m),
        (
            POST_LOAD_DISPLACEMENT,
            RetentionClass.LOST_DURING_LOAD,
            criteria.max_load_displacement_m,
        ),
    )
    for name, lost, _ in phases:
        value = get(name)
        if value is not None and value > criteria.lost_displacement_m:
            return RetentionResult(
                lost, f'{name} {value:.6g} > {criteria.lost_displacement_m:.6g}', skipped
            )
    for name, _, limit in phases:
        value = get(name)
        if value is not None and value > limit:
            return RetentionResult(
                RetentionClass.EXCESSIVE_DISPLACEMENT, f'{name} {value:.6g} > {limit:.6g}', skipped
            )
    return RetentionResult(RetentionClass.RETAINED, 'within every tolerance', skipped)


def peak_speed(samples: Sequence[tuple[float, Sequence[float]]]) -> float | None:
    """
    Return the largest speed (m/s) between consecutive ``(stamp, position)`` samples.

    A sample whose stamp is not after the previous kept sample's is ignored
    (a repeated reading). Returns None with fewer than two distinct stamps.
    """
    best: float | None = None
    previous: tuple[float, Sequence[float]] | None = None
    for stamp, position in samples:
        if previous is not None:
            if stamp <= previous[0]:
                continue
            speed = math.dist(previous[1], position) / (stamp - previous[0])
            best = speed if best is None else max(best, speed)
        previous = (stamp, position)
    return best


def joint_excursion(position: float, lower: float, upper: float) -> float:
    """Return how far ``position`` lies outside ``[lower, upper]``, as a fraction of the range."""
    if not upper > lower:
        raise ValueError(f'empty joint range [{lower}, {upper}]')
    beyond = max(lower - position, position - upper, 0.0)
    return beyond / (upper - lower)


def v2_measurements_from_v1(measurements: Mapping[str, float | None]) -> dict[str, float | None]:
    """
    Map a criterion-v1 ROS record's measurements to the v2 names.

    The v1 records measured the rest pose after the settle (placement error),
    the grasp (``displacement_before_load_m``: rest to held), the support
    removal (``drift_at_support_removal_m``) and the load window; tilt, rest
    motion and the post-load phase were not recorded.
    """
    return {
        PLACEMENT_ERROR: measurements.get('placement_error_m'),
        GRASP_DISPLACEMENT: measurements.get('displacement_before_load_m'),
        REMOVAL_DISPLACEMENT: measurements.get('drift_at_support_removal_m'),
        LOAD_DISPLACEMENT: measurements.get('displacement_under_load_m'),
        LOAD_WINDOW: measurements.get('load_window_s'),
    }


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


@dataclass(frozen=True)
class EvaluationRecordV2:
    """One trial as the evaluator saw it, classified with criterion v2."""

    trial_id: str
    gripper: str
    backend: str
    object_name: str | None
    classification: RetentionClass
    reason: str
    criteria: RetentionCriteriaV2
    measurements: Mapping[str, float | None] = field(default_factory=dict)
    skipped_checks: tuple[str, ...] = ()
    rule_version: str = EVALUATION_RULE_VERSION_V2
    source: str = 'evaluator'

    def __post_init__(self) -> None:
        """Require a trial id."""
        if not self.trial_id:
            raise ValueError('an evaluation record needs a trial id')

    def to_json(self) -> str:
        """Return the record as one JSON line."""
        data = asdict(self)
        data['classification'] = self.classification.value
        data['skipped_checks'] = list(self.skipped_checks)
        return json.dumps(data, sort_keys=True)


def write_evaluations(
    records: Iterable[EvaluationRecord] | Iterable[EvaluationRecordV2], path: Path
) -> None:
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

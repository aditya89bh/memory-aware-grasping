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
Independent retention criterion for bench laser observations (05B C07).

**Experimental.** Turns the observations of the bench displacement sensors
(``observation.SensorObservation``) and the bench's task events into one
of ``success``, ``failure`` or ``unknown`` for a retention trial. It is
defined from the task requirement and the sensors' declared uncertainty
(docs/architecture/outcome-sensing-investigation.md, sections 1 and 4),
**not** from the evaluator: it never sees evaluator data and is not
designed to reproduce criterion v2's labels. The two measure different
quantities (surface distances along two beams here; the object's centre
in three dimensions there), so disagreement is expected and is reported
by the validation (C08), not tuned away.

Criterion ``bench-laser-retention/1``:

1. **Reference.** For every beam, the mean of the valid samples in the
   reference window (the object resting on the support before the grasp,
   a task event). The reference needs ``reference_min_samples`` valid
   samples, a spread (sample sd) of at most ``reference_max_sd_factor``
   times the sensor's uncertainty (the object is at rest) and a margin of
   at least ``tolerance + guard * sigma`` to both ends of the sensor's
   measuring range, so that leaving the range implies leaving the
   tolerance. Otherwise the trial is ``unknown`` (reference_invalid).
2. **Assessment interval**: from support removal to the end of the
   post-load period (task events). Each valid sample gives a displacement
   ``d = value - reference`` with ``sigma_d = sqrt(u**2 + u_ref**2)``.
3. **Per beam**:

   - *exceeded* if ``persistence`` consecutive samples each show the
     tolerance clearly exceeded: a valid sample with
     ``|d| - guard * sigma_d > tolerance``, or a ``no_return`` or
     ``out_of_range`` sample (the surface left the measuring path, which
     by step 1 lies beyond the tolerance);
   - *within* if every valid sample satisfies
     ``|d| + guard * sigma_d <= tolerance``, no sample shows the surface
     leaving the path, and the valid samples cover the interval with no
     gap longer than ``max_gap_s`` (including the interval's ends);
   - otherwise *undecided*, with the reason (coverage_gap,
     within_guard_band, isolated_exceedance).

4. **Trial**: ``failure`` if any beam is exceeded (clear evidence on one
   axis suffices); ``success`` if every expected beam is within; else
   ``unknown``. Missing beams, unexpected sensors, calibration or unit
   mismatches and inconsistent task events give ``unknown``.

Invalid samples (``dropout``, ``uncalibrated``) are neither evidence of
retention nor of loss: they only reduce coverage. ``persistence`` rejects
an isolated sample (a reflection, a transient) as proof of failure; a
real loss or sustained displacement spans many samples at 100 Hz.

What it cannot see (by construction): displacement along the closing
axis and rotation without a surface moving along a beam. A ``success`` is
therefore "no displacement beyond the tolerance along the measured axes",
which the validation compares with criterion v2 offline.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field, replace
from enum import Enum
import hashlib
from itertools import pairwise
import json
import math

from grasping_control.experimental.outcome.observation import SensorObservation, Validity

CRITERION_VERSION = 'bench-laser-retention/1'


class Outcome(Enum):
    """The criterion's verdict for a trial."""

    SUCCESS = 'success'
    FAILURE = 'failure'
    UNKNOWN = 'unknown'


class BeamVerdict(Enum):
    """The verdict for one beam."""

    WITHIN = 'within'
    EXCEEDED = 'exceeded'
    UNDECIDED = 'undecided'


@dataclass(frozen=True)
class CriterionParameters:
    """
    The criterion's declared parameters (none fitted to evaluator labels).

    ``tolerance_m`` is the task tolerance declared in 03B; ``guard`` the
    guard band in standard uncertainties; ``max_gap_s`` the coverage
    requirement of C01 (a falling object leaves the 50 mm loss distance in
    about 0.1 s); the others are stated in the module docstring.
    """

    tolerance_m: float = 0.005
    guard: float = 3.0
    persistence: int = 2
    max_gap_s: float = 0.1
    reference_min_samples: int = 5
    reference_max_sd_factor: float = 3.0
    version: str = CRITERION_VERSION

    def __post_init__(self) -> None:
        """Reject parameters the criterion cannot apply."""
        if not self.tolerance_m > 0 or not self.max_gap_s > 0 or self.guard < 0:
            raise ValueError('tolerance and max_gap must be positive, guard non-negative')
        if self.persistence < 1 or self.reference_min_samples < 2:
            raise ValueError('persistence >= 1 and reference_min_samples >= 2 required')

    def to_record(self) -> dict[str, object]:
        """Return the parameters as a JSON-compatible record."""
        return asdict(self)

    def digest(self) -> str:
        """Return the sha256 of the canonical parameter record."""
        text = json.dumps(self.to_record(), sort_keys=True, separators=(',', ':'))
        return hashlib.sha256(text.encode()).hexdigest()


@dataclass(frozen=True)
class SensorSpec:
    """What the criterion expects of one beam's sensor (from calibration)."""

    sensor_id: str
    calibration_version: str
    range_min_m: float
    range_max_m: float
    quantity: str = 'distance'
    unit: str = 'm'


@dataclass(frozen=True)
class TaskEvents:
    """
    The bench's task events of one trial (simulation or bench time, s).

    Known to the bench because it performs them; no simulator state.
    """

    reference_start: float
    reference_end: float
    support_removed: float
    load_start: float
    load_end: float
    trial_end: float

    def problems(self) -> list[str]:
        """Return why the events cannot frame a trial (empty if they can)."""
        times = [
            self.reference_start,
            self.reference_end,
            self.support_removed,
            self.load_start,
            self.load_end,
            self.trial_end,
        ]
        if not all(math.isfinite(t) for t in times):
            return ['non_finite_event']
        if any(later < earlier for earlier, later in pairwise(times)):
            return ['events_out_of_order']
        if self.reference_end <= self.reference_start or self.trial_end <= self.support_removed:
            return ['empty_window']
        return []


@dataclass(frozen=True)
class BeamAssessment:
    """The evidence and verdict for one beam."""

    sensor_id: str
    verdict: BeamVerdict
    reasons: tuple[str, ...]
    reference_m: float | None = None
    reference_sigma_m: float | None = None
    reference_samples: int = 0
    samples: int = 0
    valid_samples: int = 0
    left_path_samples: int = 0
    max_abs_displacement_m: float | None = None
    max_sigma_m: float | None = None
    max_gap_s: float | None = None
    first_exceedance: float | None = None

    def to_record(self) -> dict[str, object]:
        """Return the assessment as a JSON-compatible record."""
        record = asdict(self)
        record['verdict'] = self.verdict.value
        record['reasons'] = list(self.reasons)
        return record


@dataclass(frozen=True)
class Assessment:
    """The criterion's result for a trial."""

    outcome: Outcome
    reasons: tuple[str, ...]
    beams: tuple[BeamAssessment, ...]
    parameters: CriterionParameters = field(default_factory=CriterionParameters)
    # When the evidence for the verdict was complete (task time): the first
    # persistent exceedance for a failure, the end of the trial otherwise.
    decided_at: float | None = None

    def to_record(self) -> dict[str, object]:
        """Return the assessment as a JSON-compatible record."""
        return {
            'criterion': self.parameters.version,
            'parameters_sha256': self.parameters.digest(),
            'outcome': self.outcome.value,
            'reasons': list(self.reasons),
            'decided_at': self.decided_at,
            'beams': [beam.to_record() for beam in self.beams],
        }


_LEFT_PATH = (Validity.NO_RETURN, Validity.OUT_OF_RANGE)


def assess(
    observations: Iterable[SensorObservation],
    events: TaskEvents,
    sensors: Sequence[SensorSpec],
    parameters: CriterionParameters | None = None,
) -> Assessment:
    """Apply the criterion to a trial's observations and task events."""
    parameters = parameters or CriterionParameters()
    problems = events.problems()
    if not sensors:
        problems.append('no_sensors')
    if problems:
        return Assessment(Outcome.UNKNOWN, tuple(problems), (), parameters)
    by_sensor: dict[str, list[SensorObservation]] = {spec.sensor_id: [] for spec in sensors}
    unexpected: set[str] = set()
    for observation in observations:
        if observation.sensor_id in by_sensor:
            by_sensor[observation.sensor_id].append(observation)
        else:
            unexpected.add(observation.sensor_id)
    beams = tuple(
        _assess_beam(spec, sorted(by_sensor[spec.sensor_id], key=_order), events, parameters)
        for spec in sensors
    )
    reasons = [f'unexpected_sensor:{name}' for name in sorted(unexpected)]
    exceeded = [beam for beam in beams if beam.verdict is BeamVerdict.EXCEEDED]
    if exceeded:
        first = min(
            beam.first_exceedance for beam in exceeded if beam.first_exceedance is not None
        )
        reasons.extend(f'exceeded:{beam.sensor_id}' for beam in exceeded)
        return Assessment(Outcome.FAILURE, tuple(reasons), beams, parameters, first)
    if all(beam.verdict is BeamVerdict.WITHIN for beam in beams) and not unexpected:
        return Assessment(Outcome.SUCCESS, tuple(reasons), beams, parameters, events.trial_end)
    reasons.extend(
        f'{reason}:{beam.sensor_id}'
        for beam in beams
        if beam.verdict is not BeamVerdict.WITHIN
        for reason in beam.reasons
    )
    return Assessment(Outcome.UNKNOWN, tuple(reasons), beams, parameters, events.trial_end)


def _order(observation: SensorObservation) -> tuple[float, int]:
    return (observation.stamp, observation.sequence)


def _assess_beam(
    spec: SensorSpec,
    samples: list[SensorObservation],
    events: TaskEvents,
    parameters: CriterionParameters,
) -> BeamAssessment:
    if not samples:
        return BeamAssessment(spec.sensor_id, BeamVerdict.UNDECIDED, ('missing',))
    mismatched = [
        sample
        for sample in samples
        if sample.calibration_version != spec.calibration_version
        or sample.quantity != spec.quantity
        or sample.unit != spec.unit
    ]
    if mismatched:
        return BeamAssessment(spec.sensor_id, BeamVerdict.UNDECIDED, ('calibration_mismatch',))
    reference_samples = [
        sample
        for sample in samples
        if events.reference_start <= sample.stamp <= events.reference_end and sample.valid
    ]
    reference = _reference(spec, reference_samples, parameters)
    if isinstance(reference, str):
        return BeamAssessment(
            spec.sensor_id,
            BeamVerdict.UNDECIDED,
            (reference,),
            reference_samples=len(reference_samples),
        )
    reference_m, reference_sigma = reference
    window = [
        sample for sample in samples if events.support_removed <= sample.stamp <= events.trial_end
    ]
    valid = [sample for sample in window if sample.valid]
    displacements = [abs(sample.value - reference_m) for sample in valid]
    sigmas = [math.hypot(sample.uncertainty, reference_sigma) for sample in valid]
    tolerance, guard = parameters.tolerance_m, parameters.guard
    first_exceedance = _first_persistent(window, reference_m, reference_sigma, parameters)
    left_path = sum(1 for sample in window if sample.validity in _LEFT_PATH)
    gap = _max_gap([sample.stamp for sample in valid], events.support_removed, events.trial_end)
    base = BeamAssessment(
        spec.sensor_id,
        BeamVerdict.UNDECIDED,
        (),
        reference_m=reference_m,
        reference_sigma_m=reference_sigma,
        reference_samples=len(reference_samples),
        samples=len(window),
        valid_samples=len(valid),
        left_path_samples=left_path,
        max_abs_displacement_m=max(displacements, default=None),
        max_sigma_m=max(sigmas, default=None),
        max_gap_s=gap,
        first_exceedance=first_exceedance,
    )
    if first_exceedance is not None:
        return replace(base, verdict=BeamVerdict.EXCEEDED)
    reasons = []
    if gap > parameters.max_gap_s:
        reasons.append('coverage_gap')
    if any(d + guard * s > tolerance for d, s in zip(displacements, sigmas, strict=True)):
        if any(d - guard * s > tolerance for d, s in zip(displacements, sigmas, strict=True)):
            reasons.append('isolated_exceedance')
        else:
            reasons.append('within_guard_band')
    if left_path:
        reasons.append('isolated_left_path')
    if reasons:
        return replace(base, reasons=tuple(reasons))
    return replace(base, verdict=BeamVerdict.WITHIN)


def _reference(
    spec: SensorSpec, samples: Sequence[SensorObservation], parameters: CriterionParameters
) -> tuple[float, float] | str:
    """Return the reference and its uncertainty, or why there is none."""
    if len(samples) < parameters.reference_min_samples:
        return 'reference_insufficient'
    values = [sample.value for sample in samples]
    mean = sum(values) / len(values)
    sd = math.sqrt(sum((value - mean) ** 2 for value in values) / (len(values) - 1))
    uncertainty = max(sample.uncertainty for sample in samples)
    if sd > parameters.reference_max_sd_factor * uncertainty:
        return 'reference_unstable'
    sigma = uncertainty / math.sqrt(len(values))
    margin = parameters.tolerance_m + parameters.guard * math.hypot(uncertainty, sigma)
    if mean - spec.range_min_m < margin or spec.range_max_m - mean < margin:
        return 'reference_near_range_limit'
    return mean, sigma


def _first_persistent(
    window: Sequence[SensorObservation],
    reference_m: float,
    reference_sigma: float,
    parameters: CriterionParameters,
) -> float | None:
    """Return when ``persistence`` consecutive samples first clearly exceed."""
    run: list[float] = []
    for sample in window:
        if sample.validity in _LEFT_PATH:
            clear = True
        elif sample.valid:
            sigma = math.hypot(sample.uncertainty, reference_sigma)
            clear = (
                abs(sample.value - reference_m) - parameters.guard * sigma > parameters.tolerance_m
            )
        else:
            continue  # an invalid sample neither breaks nor extends a run
        if not clear:
            run = []
            continue
        run.append(sample.stamp)
        if len(run) >= parameters.persistence:
            return run[0]
    return None


def _max_gap(stamps: Sequence[float], start: float, end: float) -> float:
    """Return the longest interval in [start, end] without a valid sample."""
    points = [start, *sorted(stamps), end]
    return max(later - earlier for earlier, later in pairwise(points))


def specs_from_records(records: Iterable[Mapping[str, object]]) -> list[SensorSpec]:
    """Return sensor specs from records with the SensorSpec field names."""
    specs = []
    for record in records:
        specs.append(
            SensorSpec(
                sensor_id=str(record['sensor_id']),
                calibration_version=str(record['calibration_version']),
                range_min_m=float(str(record['range_min_m'])),
                range_max_m=float(str(record['range_max_m'])),
            )
        )
    return specs

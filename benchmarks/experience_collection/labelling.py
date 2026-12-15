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
Offline labelling pipeline (05E C04), ``offline-supervision/1``.

Offline tooling, deliberately outside the runtime package
(``grasping_control``), which no module may use to read evaluator files.
ADR 0006. After a collection run has finished, this joins the completed
application records (``application.jsonl``) with the offline evaluator's
results (``evaluation_v2.jsonl``) on their unique trial ids, verifies each
pair against the experience the application stored, and attaches an
``offline-supervisory-label/1`` (``supervision``) to that experience. It is
the **only** path from evaluator files into an experience database, and
it runs offline: no controller is running, and the decisions of the run
being labelled were already taken.

Every trial yields one auditable row (``audit``), labelled or rejected with
its reason. A pair is rejected when:

- either side is missing (an application record without an evaluation,
  an evaluation without an application record), or a trial id is
  duplicated in either file (ambiguous);
- the trial id is not one the collection planned (``Expectation.planned``):
  no validation or reserved scenario can be labelled into a history;
- the application record is incomplete (no finish stamp or outcome) or its
  policy configuration is not the expected frozen one;
- the evaluator row is not criterion v2 from the evaluator, or its gripper
  or object do not match the record's gripper and the planned object;
- no experience, or more than one, carries the record's trial reference,
  or the experience was not converted from this very record (its
  ``source_sha256`` differs).

An invalid evaluation (v2 ``invalid_evaluation`` or ``invalid_placement``)
is matched and stored as a label with no outcome, so it is counted
separately and is never eligible. Only the outcome, its validity and the
hashes of the joined rows enter the label: the evaluator's measurements,
poses, object properties and contact forces stay in the evaluator's file.
Labelling again is idempotent: a trial labelled by an earlier run keeps
its label (``store``: ``already_stored``) when it joins the same record,
evaluation and class, and is rejected as a conflict otherwise; a label is
never replaced. A frozen history is refused before anything is read.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass
import json
from pathlib import Path
import time

from grasping_control.memory.conversion import source_sha256, trial_ref
from grasping_control.memory.experience import Experience
from grasping_control.memory.ingestion import has_freeze_manifest
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter
from grasping_control.memory.supervision import (
    CRITERION_VERSIONS,
    outcome_of,
    sha256_of,
    SupervisionError,
    SupervisoryLabel,
)

PIPELINE = 'offline-supervision/1'
EVALUATOR_SOURCE = 'evaluator:ros2'

LABELLED = 'labelled'
INVALID = 'invalid_evaluation'
REJECTED = 'rejected'


class LabellingError(ValueError):
    """The pipeline must not run on these inputs."""


@dataclass(frozen=True)
class Expectation:
    """What every pair of one labelling run must agree with."""

    gripper: str
    adaptive_config_sha256: str
    planned: Mapping[str, str]  # the collection's trial ids and each one's object
    provenance: Mapping[str, str]  # supervision.PROVENANCE_KEYS


@dataclass(frozen=True)
class LabellingReport:
    """The audit of one labelling run."""

    database: str
    rows: tuple[dict[str, object], ...]

    @property
    def counts(self) -> dict[str, int]:
        """Return the number of audit rows per status."""
        return dict(Counter(str(row['status']) for row in self.rows))

    @property
    def rejections(self) -> dict[str, int]:
        """Return the number of rejections per reason."""
        return dict(Counter(str(row['reason']) for row in self.rows if row['status'] == REJECTED))


def read_jsonl(path: Path) -> list[dict[str, object]]:
    """Return the rows of a JSON-lines file; refuse malformed lines."""
    rows = []
    for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError as error:
            raise LabellingError(f'{path}:{number}: {error}') from error
        if not isinstance(row, dict):
            raise LabellingError(f'{path}:{number}: not an object')
        rows.append(row)
    return rows


def _by_trial(rows: Iterable[Mapping[str, object]]) -> dict[str, list[Mapping[str, object]]]:
    grouped: dict[str, list[Mapping[str, object]]] = {}
    for row in rows:
        grouped.setdefault(str(row.get('trial_id', '')), []).append(row)
    return grouped


def _record_problem(record: Mapping[str, object], expected: Expectation) -> str:
    started, finished = record.get('started'), record.get('finished')
    outcome = record.get('outcome')
    if not isinstance(started, Mapping) or not isinstance(finished, Mapping):
        return 'incomplete application record (no start or finish)'
    if not isinstance(outcome, Mapping) or 'label' not in outcome:
        return 'incomplete application record (no outcome)'
    if record.get('gripper_id') != expected.gripper:
        return 'application record of another gripper'
    provenance = record.get('provenance')
    if (
        not isinstance(provenance, Mapping)
        or provenance.get('config_sha256') != expected.adaptive_config_sha256
    ):
        return 'application record not from the frozen adaptive configuration'
    return ''


def _evaluation_problem(
    evaluation: Mapping[str, object], record: Mapping[str, object], expected: Expectation
) -> str:  # the record's own fields were checked first
    if evaluation.get('source') != EVALUATOR_SOURCE:
        return 'evaluation not from the offline evaluator'
    if evaluation.get('rule_version') not in CRITERION_VERSIONS:
        return 'evaluation not under criterion v2'
    if evaluation.get('gripper') != expected.gripper:
        return 'evaluation of another gripper'
    if not isinstance(evaluation.get('classification'), str):
        return 'evaluation without a classification'
    _, reason = outcome_of(str(evaluation['classification']))
    if reason.startswith('unknown'):
        return 'evaluation with an unknown classification'
    if evaluation.get('object_name') != expected.planned.get(str(record.get('trial_id'))):
        return 'evaluation of another object than the planned one'
    return ''


def _experience_for(
    record: Mapping[str, object], experiences: Mapping[str, list[Experience]]
) -> tuple[Experience | None, str]:
    started = record['started']
    assert isinstance(started, Mapping)
    reference = trial_ref(
        str(record['trial_id']), float(started['wall']), float(started['monotonic'])
    )
    matches = experiences.get(reference, [])
    if not matches:
        return None, 'no stored experience for the trial'
    if len(matches) > 1:
        return None, 'ambiguous: several experiences for the trial'
    experience = matches[0]
    if experience.provenance.values.get('source_sha256') != source_sha256(record):
        return None, 'stored experience not converted from this record'
    return experience, ''


def label_trials(
    database: Path,
    records: Iterable[Mapping[str, object]],
    evaluations: Iterable[Mapping[str, object]],
    expected: Expectation,
    clock: Callable[[], float] = time.time,
) -> LabellingReport:
    """Join, verify and label; return one audit row per trial id seen."""
    if has_freeze_manifest(database):
        raise LabellingError(f'{database} is a frozen history; it is never labelled')
    if not database.exists():
        raise LabellingError(f'{database} does not exist')
    applications, results = _by_trial(records), _by_trial(evaluations)
    rows: list[dict[str, object]] = []
    store = SqliteExperienceStore(database)
    try:
        experiences: dict[str, list[Experience]] = {}
        for stored in store.find(ExperienceFilter(gripper_id=expected.gripper)):
            experiences.setdefault(stored.trial_ref, []).append(stored)
        existing = {s.label.experience_id: s.label for s in store.supervisory_labels()}
        for trial_id in sorted(set(applications) | set(results)):
            row: dict[str, object] = {'pipeline': PIPELINE, 'trial_id': trial_id}
            rows.append(row)
            found, evaluated = applications.get(trial_id, []), results.get(trial_id, [])
            reason = ''
            if trial_id not in expected.planned:
                reason = 'trial not planned by the collection'
            elif not found:
                reason = 'missing application record'
            elif not evaluated:
                reason = 'missing evaluation'
            elif len(found) > 1:
                reason = 'ambiguous: duplicate application records'
            elif len(evaluated) > 1:
                reason = 'ambiguous: duplicate evaluations'
            else:
                reason = _record_problem(found[0], expected) or _evaluation_problem(
                    evaluated[0], found[0], expected
                )
            if reason:
                row.update(status=REJECTED, reason=reason)
                continue
            record, evaluation = found[0], evaluated[0]
            experience, reason = _experience_for(record, experiences)
            if experience is None:
                row.update(status=REJECTED, reason=reason)
                continue
            classification = str(evaluation['classification'])
            outcome, invalid = outcome_of(classification)
            earlier = existing.get(experience.experience_id)
            if earlier is not None:
                # Labelled by an earlier run: kept if it joined the same pair.
                joined = (source_sha256(record), sha256_of(evaluation), classification)
                if (
                    earlier.trial_record_sha256,
                    earlier.evaluation_sha256,
                    earlier.reference_classification,
                ) != joined:
                    row.update(status=REJECTED, reason='conflicts with the stored label')
                    continue
                row.update(_labelled_row(earlier, experience, 'already_stored'))
                continue
            try:
                label = SupervisoryLabel(
                    experience_id=experience.experience_id,
                    trial_ref=experience.trial_ref,
                    trial_record_sha256=source_sha256(record),
                    evaluation_sha256=sha256_of(evaluation),
                    application_outcome=experience.outcome.label.value,
                    supervisory_outcome=outcome,
                    reference_classification=classification,
                    evaluation_valid=outcome is not None,
                    invalid_reason=invalid,
                    criterion_version=str(evaluation['rule_version']),
                    generated_at=clock(),
                    provenance=dict(expected.provenance),
                )
                status = store.submit_supervisory_label(label)
            except SupervisionError as error:
                row.update(status=REJECTED, reason=f'label refused: {error}')
                continue
            row.update(_labelled_row(label, experience, status.value))
    finally:
        store.close()
    return LabellingReport(str(database), tuple(rows))


def _labelled_row(
    label: SupervisoryLabel, experience: Experience, store: str
) -> dict[str, object]:
    outcome = label.supervisory_outcome
    return {
        'status': LABELLED if label.usable else INVALID,
        'reason': label.invalid_reason,
        'experience_id': experience.experience_id,
        'trial_ref': experience.trial_ref,
        'label_id': label.label_id,
        'store': store,
        'application_outcome': label.application_outcome,
        'supervisory_outcome': None if outcome is None else outcome.value,
        'reference_classification': label.reference_classification,
    }


def label_files(
    database: Path,
    application: Path,
    evaluation: Path,
    expected: Expectation,
    audit: Path,
    clock: Callable[[], float] = time.time,
) -> LabellingReport:
    """Label a run's files and append every audit row to ``audit``."""
    report = label_trials(
        database, read_jsonl(application), read_jsonl(evaluation), expected, clock
    )
    with audit.open('a', encoding='utf-8') as stream:
        for row in report.rows:
            stream.write(json.dumps(row, sort_keys=True) + '\n')
    return report

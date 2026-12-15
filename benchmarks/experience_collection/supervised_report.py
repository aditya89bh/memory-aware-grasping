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

r"""
Report and verify a simulation-supervised collection (05E C07, 05F C09).

Reads one collection output directory (``<output>/<gripper>/``, after
``collect.py run`` and ``collect.py label``) and writes nothing back. For
each gripper it reports:

- totals: planned, attempted, recorded, evaluated, labelled, invalid
  evaluations, rejected (by reason), replacements;
- application outcomes (UNKNOWN kept) and supervisory outcomes (valid
  successes and failures), and criterion v2 classes;
- eligible experiences: those with a valid supervisory label (eligibility
  itself is decided later, per decision, by the eligibility policy);
- distributions of the supervisory outcome by object category, condition
  (the scenario's load) and initial effort.

and checks (each ``True`` when it holds):

- the database passes SQLite's integrity check, and every stored label
  verifies (content hash and id; the store raises otherwise);
- no trial id is recorded twice, and every recorded trial was planned;
- every experience has exactly one audit row, labelled or rejected, and
  every stored label names a stored experience of this gripper;
- no stored experience or label carries an evaluator-only key, and every
  application outcome is the application's own (``unknown`` unless the
  application observed otherwise; a label never changes it).

    python benchmarks/experience_collection/supervised_report.py \
        --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml \
        --output results/experience_collection/sim_supervised_pilot --json report.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Mapping, Sequence
import importlib.util
import json
from pathlib import Path
import sqlite3
import sys
from typing import Any

from grasping_control.application.collection import load_collection_config
from grasping_control.memory.conversion import trial_ref
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter

HERE = Path(__file__).resolve().parent
EVALUATOR_KEYS = (
    'measurements',
    'criteria',
    'classification',
    'object_name',
    'object_pose',
    'odometry',
    'contact_force',
    'displacement_m',
)


def _collect() -> Any:  # noqa: ANN401 (a module loaded by path)
    spec = importlib.util.spec_from_file_location('collection_runner', HERE / 'collect.py')
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _rows(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line]


def _condition(trial_id: str) -> str:
    # ...-r<repetition>-<load>-e<effort>
    return trial_id.rsplit('-', 2)[1]


def _share(counter: Mapping[str, Counter[str]]) -> dict[str, dict[str, int]]:
    return {key: dict(sorted(value.items())) for key, value in sorted(counter.items())}


def report_gripper(directory: Path, planned: Mapping[str, object]) -> dict[str, Any]:
    """Return the report and the checks of one gripper's collection directory."""
    records = _rows(directory / 'application.jsonl')
    evaluations = _rows(directory / 'evaluation_v2.jsonl')
    attempts = _rows(directory / 'attempts.jsonl')
    audit = _rows(directory / 'labelling.jsonl')
    runs = _rows(directory / 'runs.jsonl')
    recorded = Counter(str(r['trial_id']) for r in records)
    # The latest audit row per trial (labelling is idempotent; re-runs append).
    latest = {str(row['trial_id']): row for row in audit}
    database = directory / 'experience.sqlite'
    with sqlite3.connect(f'file:{database}?mode=ro', uri=True) as raw:
        integrity = raw.execute('PRAGMA integrity_check').fetchone()[0]
    with SqliteExperienceStore(database) as store:
        experiences = list(store.find(ExperienceFilter()))
        labels = [stored.label for stored in store.supervisory_labels()]
    by_experience = {label.experience_id: label for label in labels}
    # Each experience's trial, through the opaque reference of its record.
    by_reference = {
        trial_ref(
            str(r['trial_id']), float(r['started']['wall']), float(r['started']['monotonic'])
        ): str(r['trial_id'])
        for r in records
    }
    trial_of = {e.experience_id: by_reference.get(e.trial_ref, '') for e in experiences}
    by_category: dict[str, Counter[str]] = {}
    by_condition: dict[str, Counter[str]] = {}
    by_effort: dict[str, Counter[str]] = {}
    for experience in experiences:
        label = by_experience.get(experience.experience_id)
        outcome = (
            'unlabelled'
            if label is None
            else (label.supervisory_outcome.value if label.usable else 'invalid')  # type: ignore[union-attr]
        )
        category = experience.object_context.get('category')
        key = str(category.value) if category is not None and category.available else 'none'
        by_category.setdefault(key, Counter())[outcome] += 1
        trial = trial_of.get(experience.experience_id, '')
        by_condition.setdefault(_condition(trial) if trial else '?', Counter())[outcome] += 1
        by_effort.setdefault(f'{experience.initial_parameters.effort:g}', Counter())[outcome] += 1
    payloads = [json.dumps(e.to_dict()) for e in experiences] + [
        json.dumps(label.to_dict()) for label in labels
    ]
    statuses = Counter(str(row['status']) for row in latest.values())
    return {
        'gripper': directory.name,
        'planned': len(planned),
        'attempted': len(attempts),
        'recorded': len(records),
        'evaluated': len(evaluations),
        'experiences': len(experiences),
        'replacements': sorted({r for run in runs for r in run.get('replacements', [])}),
        'run_problems': [p for run in runs for p in run.get('problems', [])],
        'labelling': dict(sorted(statuses.items())),
        'rejections': dict(
            sorted(
                Counter(
                    str(row['reason']) for row in latest.values() if row['status'] == 'rejected'
                ).items()
            )
        ),
        'application_outcomes': dict(
            sorted(Counter(e.outcome.label.value for e in experiences).items())
        ),
        'supervisory_outcomes': dict(
            sorted(
                Counter(
                    label.supervisory_outcome.value if label.usable else 'invalid'  # type: ignore[union-attr]
                    for label in labels
                ).items()
            )
        ),
        'classifications': dict(
            sorted(Counter(label.reference_classification for label in labels).items())
        ),
        'eligible_experiences': sum(label.usable for label in labels),
        'by_category': _share(by_category),
        'by_condition': _share(by_condition),
        'by_effort': _share(by_effort),
        'checks': {
            'sqlite_integrity': integrity == 'ok',
            'labels_verified': True,  # supervisory_labels() raises on a mismatch
            'no_duplicate_records': all(n == 1 for n in recorded.values()),
            'only_planned_trials': set(recorded) <= set(planned),
            'one_audit_row_per_trial': set(latest)
            == set(recorded) | {str(e['trial_id']) for e in evaluations},
            'every_experience_from_a_record': all(trial_of.values()),
            'every_experience_audited': all(trial in latest for trial in trial_of.values()),
            'labels_name_stored_experiences': set(by_experience)
            <= {e.experience_id for e in experiences},
            'one_label_per_experience': len(by_experience) == len(labels),
            'no_evaluator_keys_stored': not any(
                f'"{key}' in payload for payload in payloads for key in EVALUATOR_KEYS
            ),
            'application_outcomes_unchanged': all(
                by_experience[e.experience_id].application_outcome == e.outcome.label.value
                for e in experiences
                if e.experience_id in by_experience
            ),
        },
    }


def report(config_path: Path, output: Path, grippers: Sequence[str]) -> dict[str, Any]:
    """Return the report of every gripper directory under ``output``."""
    collect = _collect()
    config = load_collection_config(config_path)
    result: dict[str, Any] = {
        'collection': {'version': config.version, 'mode': config.mode, 'sha256': config.sha256},
        'grippers': {},
    }
    for gripper in grippers:
        directory = output / gripper
        if directory.is_dir():
            planned = collect.planned_trials(config, gripper)
            result['grippers'][gripper] = report_gripper(directory, planned)
    return result


def main(argv: Sequence[str] | None = None) -> int:
    """Print (and optionally write) the report; exit 1 if a check fails."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--grippers', nargs='+', default=['franka_hand', 'robotiq_2f85'])
    parser.add_argument('--json', type=Path, default=None)
    args = parser.parse_args(argv)
    result = report(args.config, args.output, args.grippers)
    text = json.dumps(result, indent=1)
    if args.json is not None:
        args.json.write_text(text + '\n', encoding='utf-8')
    print(text)
    failed = [
        f'{gripper}: {name}'
        for gripper, entry in result['grippers'].items()
        for name, ok in entry['checks'].items()
        if not ok
    ]
    if failed:
        print('FAILED CHECKS: ' + ', '.join(failed), file=sys.stderr)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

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
Quality of a simulation-supervised history (05F C10).

Reads one gripper's labelled experience database (read-only) and its
labelling audit and reports, without changing the collection, the
thresholds or anything else:

- balance: supervisory successes, failures and invalid evaluations, by
  object category, by load condition and by initial effort;
- coverage: experiences per category and per effort, distinct objects
  and distinct (object, load) tasks;
- retrieval feature availability: the share of experiences in which each
  similarity attribute (memory_selection.yaml) is available;
- duplicates and correlation: experiences with identical retrieval
  features and effort (exact duplicates), experiences per identical
  feature vector, and outcome agreement within a task (the five efforts
  of one object and load: unanimous success, unanimous failure or
  mixed), which says how much the five efforts are independent evidence
  about the effort;
- eligibility and compatibility: experiences inside the +/-20 % band and
  the effort range, valid observations, the gripper and backend, the
  schema version;
- selection bias: what the history cannot represent (only the
  development split, repetition 0, the declared categories, and
  application outcomes that are unknown).

    python benchmarks/experience_collection/quality.py \
        --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml \
        --directory results/.../franka_hand --json quality_franka_hand.json
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from collections.abc import Sequence
import json
from pathlib import Path
import sys
from typing import Any

from grasping_control.application.collection import load_collection_config
from grasping_control.memory.experience import Experience
from grasping_control.memory.selection_config import load_selection_config
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter

# A similarity attribute and the context attributes it reads.
FEATURES = {
    'grip_width_m': ('object', ('grip_width_m',)),
    'mass_kg': ('object', ('mass_kg',)),
    'friction': ('object', ('friction',)),
    'shape': ('object', ('shape',)),
    'expected_load': ('environment', ('expected_load_n', 'expected_load_direction')),
    'material': ('object', ('material',)),
    'category': ('object', ('category',)),
}


def _value(experience: Experience, context: str, name: str) -> object:
    model = experience.object_context if context == 'object' else experience.environment_context
    value = model.get(name)
    return value.value if value is not None and value.available else None


def _features(experience: Experience) -> tuple[object, ...]:
    return tuple(
        _value(experience, context, name) for context, names in FEATURES.values() for name in names
    )


def quality(directory: Path, config: Path) -> dict[str, Any]:
    """Return the quality report of one gripper's labelled database."""
    collection = load_collection_config(config)
    selection = load_selection_config()
    band = float(selection.eligibility['initial_effort_band'])
    with SqliteExperienceStore(directory / 'experience.sqlite') as store:
        experiences = list(store.find(ExperienceFilter()))
        labels = {s.label.experience_id: s.label for s in store.supervisory_labels()}
    audit = {}
    for line in (directory / 'labelling.jsonl').read_text(encoding='utf-8').splitlines():
        row = json.loads(line)
        audit[str(row['trial_id'])] = row
    trial_of = {
        str(row['experience_id']): trial for trial, row in audit.items() if 'experience_id' in row
    }

    def outcome(experience: Experience) -> str:
        label = labels.get(experience.experience_id)
        if label is None:
            return 'unlabelled'
        if label.supervisory_outcome is None:
            return 'invalid'
        return label.supervisory_outcome.value

    def task(experience: Experience) -> str:
        trial = trial_of.get(experience.experience_id, '')
        return trial.rsplit('-e', 1)[0] if trial else experience.experience_id

    def load(experience: Experience) -> str:
        trial = trial_of.get(experience.experience_id, '')
        return trial.rsplit('-', 2)[1] if trial else '?'

    def tabulate(key: Any) -> dict[str, dict[str, int]]:  # noqa: ANN401
        table: dict[str, Counter[str]] = defaultdict(Counter)
        for experience in experiences:
            table[str(key(experience))][outcome(experience)] += 1
        return {k: dict(sorted(v.items())) for k, v in sorted(table.items())}

    def category(experience: Experience) -> object:
        return _value(experience, 'object', 'category')

    def effort(experience: Experience) -> str:
        return f'{experience.initial_parameters.effort:g}'

    vectors = Counter(_features(e) for e in experiences)
    exact = Counter((_features(e), e.initial_parameters.effort) for e in experiences)
    per_task: dict[str, list[str]] = defaultdict(list)
    for experience in experiences:
        per_task[task(experience)].append(outcome(experience))
    agreement = Counter(
        'unanimous_success'
        if set(o) == {'success'}
        else 'unanimous_failure'
        if set(o) == {'failure'}
        else 'with_invalid'
        if 'invalid' in o or 'unlabelled' in o
        else 'mixed'
        for o in per_task.values()
    )
    availability = {
        feature: sum(
            all(_value(e, context, name) is not None for name in names) for e in experiences
        )
        / len(experiences)
        if experiences
        else 0.0
        for feature, (context, names) in FEATURES.items()
    }
    grid = collection.grippers[directory.name]
    inside_band = sum(
        e.initial_parameters.effort is not None
        and abs(e.initial_parameters.effort - grid.baseline) <= band * grid.baseline + 1e-9
        for e in experiences
    )
    totals = Counter(outcome(e) for e in experiences)
    valid = totals['success'] + totals['failure']
    return {
        'gripper': directory.name,
        'experiences': len(experiences),
        'supervisory_outcomes': dict(sorted(totals.items())),
        'success_share_of_valid': totals['success'] / valid if valid else None,
        'application_outcomes': dict(Counter(e.outcome.label.value for e in experiences)),
        'by_category': tabulate(category),
        'by_condition': tabulate(load),
        'by_effort': tabulate(effort),
        'coverage': {
            'objects': len({task(e).rsplit('-', 2)[0] for e in experiences}),
            'tasks': len(per_task),
            'experiences_per_task': dict(Counter(len(v) for v in per_task.values())),
            'categories': dict(Counter(str(category(e)) for e in experiences)),
            'efforts': dict(Counter(effort(e) for e in experiences)),
        },
        'feature_availability': availability,
        'duplicates': {
            'distinct_feature_vectors': len(vectors),
            'experiences_per_feature_vector': dict(Counter(vectors.values())),
            'exact_duplicates_feature_and_effort': sum(n - 1 for n in exact.values() if n > 1),
        },
        'within_task_outcome_agreement': dict(agreement),
        'eligibility': {
            'frozen_baseline_effort': grid.baseline,
            'band': band,
            'inside_band': inside_band,
            'valid_observations': sum(e.measurement_validity.valid for e in experiences),
            'grippers': dict(Counter(e.hardware.gripper_id for e in experiences)),
            'backends': dict(Counter(e.hardware.backend_id for e in experiences)),
            'schema_versions': dict(Counter(e.schema_version for e in experiences)),
            'effort_units': dict(Counter(e.hardware.effort_unit for e in experiences)),
        },
        'selection_bias': [
            'development split only (no validation or reserved objects)',
            'placement repetition 0 only',
            'one adaptive configuration; only the initial effort varies (5 grid values)',
            'outcomes are simulation supervision (MuJoCo, criterion v2), not hardware',
            'the application outcome is unknown for every trial without an observation',
        ],
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Print (and optionally write) the quality report of each directory."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--directory', type=Path, action='append', required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--json', type=Path, default=None)
    args = parser.parse_args(argv)
    results = [quality(d, args.config) for d in args.directory]
    text = json.dumps(results, indent=1, default=str)
    if args.json is not None:
        args.json.write_text(text + '\n', encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())

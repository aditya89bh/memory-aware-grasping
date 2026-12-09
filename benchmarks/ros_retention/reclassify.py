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
Classify criterion-v1 ROS 2 retention records with criterion v2, retrospectively.

Reads an evaluation.jsonl written by measure.py for criterion v1 (rule
``evaluator-retention/1``), maps its measurements to the v2 names
(grasping_simulation.evaluation.v2_measurements_from_v1) and classifies
each trial with ``classify_retention_v2(..., retrospective=True)``: the
tilt, rest-motion and post-load checks were not measured in v1 and are
listed as skipped in every record. The v1 file is only read. Writes
``evaluation_v2_retrospective.jsonl`` and ``summary.json`` (v1 label against
v2 classification, by split and gripper; every changed trial) into
``--output``.

    python benchmarks/ros_retention/reclassify.py \
        results/ros_retention/development_validation/evaluation.jsonl \
        --output results/ros_retention/criterion_v2_retrospective
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
import json
from pathlib import Path
import sys

from grasping_simulation.evaluation import (
    classify_retention_v2,
    EVALUATION_RULE_VERSION,
    EVALUATION_RULE_VERSION_V2_RETROSPECTIVE,
    EvaluationRecordV2,
    RetentionClass,
    RetentionCriteriaV2,
    v2_measurements_from_v1,
    write_evaluations,
)
from grasping_simulation.experimental_scenarios import load_scenarios, ScenarioSet


def reclassify(
    records: Sequence[dict[str, object]], criteria: RetentionCriteriaV2
) -> list[EvaluationRecordV2]:
    """Return the v2 (retrospective) records of the v1 ``records``."""
    out = []
    for record in records:
        if record['rule_version'] != EVALUATION_RULE_VERSION:
            raise ValueError(f'{record["trial_id"]} is not a criterion-v1 record')
        measurements = record['measurements']
        assert isinstance(measurements, dict)
        mapped = v2_measurements_from_v1(measurements)
        result = classify_retention_v2(mapped, criteria, retrospective=True)
        out.append(
            EvaluationRecordV2(
                str(record['trial_id']),
                str(record['gripper']),
                str(record['backend']),
                str(record['object_name']),
                result.classification,
                result.reason,
                criteria,
                mapped,
                result.skipped,
                EVALUATION_RULE_VERSION_V2_RETROSPECTIVE,
                str(record['source']),
            )
        )
    return out


def summarize(
    v1: Sequence[dict[str, object]], v2: Sequence[EvaluationRecordV2], scenarios: ScenarioSet
) -> dict[str, object]:
    """Tabulate v1 labels against v2 classifications; list every changed trial."""
    table: Counter[tuple[str, str, str, str]] = Counter()
    changed = []
    for old, new in zip(v1, v2, strict=True):
        split = scenarios.split_of(str(old['object_name']))
        table[(split, new.gripper, str(old['label']), new.classification.value)] += 1
        if (old['label'] == 'retained') != (new.classification is RetentionClass.RETAINED):
            changed.append(
                {
                    'trial_id': new.trial_id,
                    'split': split,
                    'v1_label': old['label'],
                    'v2_classification': new.classification.value,
                    'v2_reason': new.reason,
                }
            )
    return {
        'rule_versions': [EVALUATION_RULE_VERSION, EVALUATION_RULE_VERSION_V2_RETROSPECTIVE],
        'skipped_checks': sorted({check for record in v2 for check in record.skipped_checks}),
        'trials': len(v2),
        'table': [
            {'split': s, 'gripper': g, 'v1_label': a, 'v2_classification': b, 'trials': n}
            for (s, g, a, b), n in sorted(table.items())
        ],
        'retained_v1_not_retained_v2': [c for c in changed if c['v1_label'] == 'retained'],
        'retained_v2_not_retained_v1': [c for c in changed if c['v1_label'] != 'retained'],
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Reclassify a v1 evaluation file; print the changed trials."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('evaluations', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    v1 = [json.loads(line) for line in args.evaluations.read_text(encoding='utf-8').splitlines()]
    v2 = reclassify(v1, RetentionCriteriaV2())
    summary = summarize(v1, v2, load_scenarios())
    args.output.mkdir(parents=True, exist_ok=True)
    write_evaluations(v2, args.output / 'evaluation_v2_retrospective.jsonl')
    (args.output / 'summary.json').write_text(
        json.dumps(summary, indent=2, sort_keys=True) + '\n', encoding='utf-8'
    )
    for key in ('retained_v1_not_retained_v2', 'retained_v2_not_retained_v1'):
        entries = summary[key]
        assert isinstance(entries, list)
        print(f'{key}: {len(entries)}')
        for entry in entries:
            print(f'  {entry["trial_id"]}: {entry["v2_classification"]} ({entry["v2_reason"]})')
    return 0


if __name__ == '__main__':
    sys.exit(main())

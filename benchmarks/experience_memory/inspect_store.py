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
Summarise an experience store and show one explained retrieval per gripper (04C C40).

    python benchmarks/experience_memory/inspect_store.py --db experiences.db \
        --output summary.json

Reads the store only (nothing is written to it). The summary counts the
experiences by gripper, policy, outcome label, reliability, evidence type
and available object dimension, and scans the database's full SQL dump
for words that would reveal the evaluator or the evaluation scenarios.
The retrieval example ranks the stored experiences for a query built
from the first experience of each gripper (its hardware and its declared
object context only): it shows the components, missing attributes,
compatibility and the experiences rejected, for instance those of the
other gripper. It recommends nothing.
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
import json
from pathlib import Path
import sqlite3
import sys

from grasping_control.memory.context import ContextSource, object_context
from grasping_control.memory.similarity import Query, rank
from grasping_control.memory.sqlite_store import SqliteExperienceStore
from grasping_control.memory.store import ExperienceFilter

# Words that would reveal the evaluator, its labels or the scenario names.
LEAKS = (
    'evaluator',
    'ground_truth',
    'displacement',
    'lost_during',
    'excessive',
    'invalid_evaluation',
    'scenario',
    'benchmark',
    'v2-',
    'down_10n',
    'lateral_2n5',
    'cyl_s',
    'box_s',
)


def summarise(database: Path, k: int = 3) -> dict[str, object]:
    """Return the summary and the retrieval examples of ``database``."""
    store = SqliteExperienceStore(database)
    try:
        experiences = list(store.find(ExperienceFilter()))
    finally:
        store.close()
    connection = sqlite3.connect(database)
    try:
        dump = '\n'.join(connection.iterdump())
    finally:
        connection.close()
    examples: dict[str, object] = {}
    for gripper in sorted({e.hardware.gripper_id for e in experiences}):
        first = next(e for e in experiences if e.hardware.gripper_id == gripper)
        declared = {
            name: value
            for name, value in first.object_context.attributes.items()
            if value.source is ContextSource.DECLARED
        }
        query = Query(first.hardware, object_context(**declared))
        examples[gripper] = {
            'query_object': {n: v.to_dict() for n, v in declared.items()},
            'retrieval': rank(query, experiences, k).to_dict(),
        }
    return {
        'database': str(database),
        'experiences': len(experiences),
        'by_gripper': dict(Counter(e.hardware.gripper_id for e in experiences)),
        'by_policy': dict(Counter(e.execution.policy for e in experiences)),
        'outcome_labels': dict(Counter(e.outcome.label.value for e in experiences)),
        'reliability': dict(Counter(e.outcome.reliability.value for e in experiences)),
        'evidence_types': dict(Counter(t for e in experiences for t in e.outcome.evidence_types)),
        'available_dimensions': dict(
            Counter(d for e in experiences for d in e.available_dimensions)
        ),
        'leaks_in_sql_dump': [word for word in LEAKS if word in dump],
        'retrieval_examples': examples,
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Parse the arguments, summarise and write the JSON."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--db', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--k', type=int, default=3)
    arguments = parser.parse_args(argv)
    summary = summarise(arguments.db, arguments.k)
    arguments.output.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(
        json.dumps({key: value for key, value in summary.items() if key != 'retrieval_examples'})
    )
    return 1 if summary['leaks_in_sql_dump'] else 0


if __name__ == '__main__':
    sys.exit(main())

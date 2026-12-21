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
Memory readiness on development queries (05F C13).

For one gripper's **frozen** history, asks the memory advisor (the
memory-aware controller's own decision path, read-only, no ROS 2, no
trial executed) for a recommendation on every development query: each
distinct (object, load) task of the gripper's development scenarios,
declared from the explicit task inputs exactly as the collection and E1
declare it (E1's development repetitions 1 and 2 share these contexts).
Nothing is written to the history and no decision is logged.

Reports, per gripper and policy (memory-eligibility/1, or the policy
file given):

- the share of queries that retrieve at least one supporting (eligible)
  experience, that recommend from memory, that fall back (with the
  reasons), and whose recommendation differs from the frozen effort;
- the distribution of recommended efforts;
- the similarity and coverage of the retrieved top k;
- the eligibility roles and the reasons for rejecting retrieved
  experiences.

These are readiness statistics of the decision logic on the development
split, not outcomes: no trial is run.

    python benchmarks/experience_collection/readiness.py \
        --history results/.../franka_hand/experience.sqlite \
        --eligibility-policy \
            ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml \
        --json readiness_franka_hand.json
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
import importlib.util
import json
from pathlib import Path
import statistics
import sys
from typing import Any

from grasping_control.application.adaptive_config import load_adaptive_config
from grasping_control.capabilities import load_capabilities
from grasping_control.memory.advisor import MemoryAdvisor
from grasping_control.memory.eligibility_policy import load_eligibility_policy
from grasping_control.memory.freeze import open_frozen
from grasping_control.memory.recommendation import MEMORY
from grasping_control.memory.selection_config import load_selection_config

HERE = Path(__file__).resolve().parent


def _collect() -> Any:  # noqa: ANN401 (a module loaded by path)
    spec = importlib.util.spec_from_file_location('collection_runner', HERE / 'collect.py')
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _quantiles(values: Sequence[float]) -> dict[str, float] | None:
    if not values:
        return None
    ordered = sorted(values)
    return {
        'n': len(ordered),
        'min': ordered[0],
        'median': statistics.median(ordered),
        'max': ordered[-1],
        'mean': statistics.fmean(ordered),
    }


def _reason_key(reason: str) -> str:
    """Return a reason without its numbers, for counting."""
    words = [w for w in reason.split() if not any(ch.isdigit() for ch in w)]
    return ' '.join(words)


def readiness(
    history: Path, policy_path: Path | None, selection_path: Path | None = None
) -> dict[str, Any]:
    """Return the readiness statistics of one frozen history."""
    collect = _collect()
    bench = collect.bench
    gripper = bench._history_gripper(history)
    selection = load_selection_config(selection_path)
    policy = None if policy_path is None else load_eligibility_policy(policy_path)
    frozen = load_adaptive_config(load_capabilities(), bench.DEFAULT_ADAPTIVE_CONFIG)
    inputs = collect.task_inputs.load_task_inputs()
    tasks = {
        (scenario.object_name, scenario.load.name)
        for scenario in collect.development_scenarios(gripper, (0, 1, 2))
    }
    rows: list[dict[str, Any]] = []
    with open_frozen(history) as view:
        advisor = MemoryAdvisor(
            view, selection, frozen, gripper, bench.BACKEND, bench.DEPLOYMENT, policy=policy
        )
        for object_name, load_name in sorted(tasks):
            width = collect.scenes.find_object(object_name).width
            context = inputs.context(
                f'readiness-{gripper}-{object_name}-{load_name}',
                object_name,
                load_name,
                collect.retention.declared_category(width) or None,
            )
            recommendation = advisor.advise(context).recommendation
            retrieval, eligibility = recommendation.retrieval, recommendation.eligibility
            frozen_effort = recommendation.baseline.parameters.initial_effort
            rows.append(
                {
                    'object': object_name,
                    'load': load_name,
                    'category': context.object_category,
                    'source': recommendation.source,
                    'effort': recommendation.parameters.initial_effort,
                    'frozen_effort': frozen_effort,
                    'reason': recommendation.reasons[0] if recommendation.reasons else '',
                    'retrieved': [
                        {
                            'experience_id': r.experience_id,
                            'similarity': r.score.score,
                            'coverage': r.score.coverage,
                        }
                        for r in (retrieval.retrieved if retrieval else ())
                    ],
                    'roles': Counter(e.role for e in eligibility.entries)
                    if eligibility
                    else Counter(),
                    'rejections': [
                        _reason_key(r)
                        for e in (eligibility.entries if eligibility else ())
                        if e.role == 'rejected'
                        for r in e.reasons
                    ],
                    'supporting': len(eligibility.supporting) if eligibility else 0,
                }
            )
    n = len(rows)
    memory = [r for r in rows if r['source'] == MEMORY]
    return {
        'history': str(history),
        'history_sha256': view.sha256,
        'gripper': gripper,
        'policy': 'memory-eligibility/1' if policy is None else policy.version,
        'selection': selection.identity(),
        'queries': n,
        'retrieving_eligible': sum(r['supporting'] > 0 for r in rows),
        'recommending': len(memory),
        'falling_back': n - len(memory),
        'differing_from_frozen': sum(abs(r['effort'] - r['frozen_effort']) > 1e-9 for r in memory),
        'shares': {
            'retrieving_eligible': sum(r['supporting'] > 0 for r in rows) / n if n else 0.0,
            'recommending': len(memory) / n if n else 0.0,
            'falling_back': (n - len(memory)) / n if n else 0.0,
            'differing_from_frozen': sum(
                abs(r['effort'] - r['frozen_effort']) > 1e-9 for r in memory
            )
            / n
            if n
            else 0.0,
        },
        'recommended_efforts': dict(sorted(Counter(f'{r["effort"]:g}' for r in memory).items())),
        'fallback_reasons': dict(
            Counter(_reason_key(r['reason']).split(':')[0] for r in rows if r['source'] != MEMORY)
        ),
        'similarity_top_k': _quantiles([x['similarity'] for r in rows for x in r['retrieved']]),
        'coverage_top_k': _quantiles([x['coverage'] for r in rows for x in r['retrieved']]),
        'best_similarity': _quantiles(
            [r['retrieved'][0]['similarity'] for r in rows if r['retrieved']]
        ),
        'eligibility_roles': dict(sum((r['roles'] for r in rows), Counter())),
        'rejection_reasons': dict(Counter(x for r in rows for x in r['rejections']).most_common()),
        'by_category': {
            category: {
                'queries': sum(r['category'] == category for r in rows),
                'recommending': sum(r['category'] == category for r in memory),
            }
            for category in sorted({str(r['category']) for r in rows})
        },
        'decisions': [
            {k: v for k, v in r.items() if k not in ('roles', 'rejections')} for r in rows
        ],
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Print (and optionally write) the readiness of each history given."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--history', type=Path, action='append', required=True)
    parser.add_argument('--eligibility-policy', type=Path, default=None)
    parser.add_argument('--memory-config', type=Path, default=None)
    parser.add_argument('--json', type=Path, default=None)
    args = parser.parse_args(argv)
    results = [readiness(h, args.eligibility_policy, args.memory_config) for h in args.history]
    if args.json is not None:
        args.json.write_text(json.dumps(results, indent=1, default=str) + '\n', encoding='utf-8')
    for result in results:
        print(
            json.dumps(
                {k: v for k, v in result.items() if k != 'decisions'}, indent=1, default=str
            )
        )
    return 0


if __name__ == '__main__':
    sys.exit(main())

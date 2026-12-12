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
Bounded tuning of the adaptive controller on development scenarios (C20).

The search space and the selection rule are declared in tuning.yaml
before any run. Each candidate is a copy of the adaptive configuration
with one gripper's hold effort and contact speed changed, run with
benchmark.py (full ROS 2 and MuJoCo loop) on the development split's
first repetition. Candidates already run (their run.json exists) are not
run again.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=82 python benchmarks/adaptive_grasping/tune_adaptive.py \
        --output results/adaptive_grasping/tuning

Results: <gripper>/<candidate>/ (benchmark output and config.yaml),
summary.json (per-candidate metrics) and selection.json.
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterator, Mapping, Sequence
import copy
from dataclasses import asdict, dataclass
import gzip
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
TUNING = HERE / 'tuning.yaml'


@dataclass(frozen=True)
class Candidate:
    """One point of the search space for one gripper."""

    gripper: str
    hold_effort: float
    contact: str  # 'frozen' or 'slow'

    @property
    def name(self) -> str:
        """Return the candidate's directory and version name."""
        return f'hold{self.hold_effort:g}-{self.contact}'


def candidates(tuning: Mapping[str, object], gripper: str) -> list[Candidate]:
    """Return the declared candidates for ``gripper`` (the seed first)."""
    grippers = tuning['grippers']
    assert isinstance(grippers, dict)
    efforts = grippers[gripper]['hold_effort']
    contacts = tuning['contact']
    assert isinstance(contacts, list)
    return [Candidate(gripper, float(e), str(c)) for c in contacts for e in efforts]


def candidate_config(
    base: Mapping[str, object], tuning: Mapping[str, object], candidate: Candidate
) -> dict[str, object]:
    """Return the configuration file contents for ``candidate``."""
    config = copy.deepcopy(dict(base))
    config['version'] = f'{config["version"]}+tuning.{candidate.gripper}.{candidate.name}'
    grippers = tuning['grippers']
    assert isinstance(grippers, dict)
    controllers = config['controllers']
    assert isinstance(controllers, list)
    for controller in controllers:
        if controller['gripper'] != candidate.gripper:
            continue
        controller['hold']['effort']['value'] = candidate.hold_effort
        if candidate.contact == 'slow':
            controller['contact']['speed']['value'] = float(
                grippers[candidate.gripper]['contact_speed']
            )
            controller['approach']['until_margin_m'] = float(str(tuning['approach_margin_m']))
    return config


def _lines(path: Path) -> Iterator[dict[str, object]]:
    """Yield the JSON lines of ``path`` or, if only that exists, ``path``.gz."""
    packed = path.with_name(path.name + '.gz')
    if not path.exists() and not packed.exists():
        return
    with (
        path.open(encoding='utf-8') if path.exists() else gzip.open(packed, 'rt', encoding='utf-8')
    ) as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def summarise(directory: Path) -> dict[str, object]:
    """Return a candidate run's metrics (from its benchmark output)."""
    evaluations = list(_lines(directory / 'evaluation_v2.jsonl'))
    applications = list(_lines(directory / 'application.jsonl'))
    loads = list(_lines(directory / 'load.jsonl'))
    classes = Counter(str(e['classification']) for e in evaluations)
    terminations = Counter(str(a['policy'].get('termination', '')) for a in applications)  # type: ignore[attr-defined]
    final_states = Counter(str(a['policy'].get('final_state', '')) for a in applications)  # type: ignore[attr-defined]
    adjustments = [int(a['policy'].get('adjustment_count', 0)) for a in applications]  # type: ignore[attr-defined]
    durations = [float(str(a['duration_s'])) for a in applications]
    release_problems = sum(1 for row in loads if row.get('release_problem'))
    execution = (
        release_problems
        + final_states['recovery_required']
        + terminations['communication_failure']
    )
    return {
        'trials': len(evaluations),
        'classifications': dict(sorted(classes.items())),
        'retained': classes['retained'],
        'invalid_evaluation': classes['invalid_evaluation'],
        'terminations': dict(sorted(terminations.items())),
        'final_states': dict(sorted(final_states.items())),
        'release_problems': release_problems,
        'execution_problems': execution,
        'adjustments': sum(adjustments),
        'trials_adjusted': sum(1 for a in adjustments if a),
        'mean_duration_s': sum(durations) / len(durations) if durations else None,
    }


def select(
    seed: Candidate, metrics: Mapping[Candidate, Mapping[str, object]]
) -> dict[str, object]:
    """Apply the declared selection rule (tuning.yaml) for one gripper."""
    base = metrics[seed]

    def number(candidate: Candidate, key: str) -> int:
        return int(str(metrics[candidate][key]))

    eligible = [
        c
        for c in metrics
        if number(c, 'invalid_evaluation') <= number(seed, 'invalid_evaluation')
        and number(c, 'execution_problems') <= number(seed, 'execution_problems')
    ]
    excluded = sorted(c.name for c in metrics if c not in eligible)
    ranked = sorted(
        eligible,
        key=lambda c: (-number(c, 'retained'), c.hold_effort, c.contact != 'frozen'),
    )
    best = ranked[0]
    improved = number(best, 'retained') > int(str(base['retained']))
    chosen = best if improved else seed
    return {
        'seed': seed.name,
        'excluded': excluded,
        'ranking': [c.name for c in ranked],
        'best': best.name,
        'improves_on_seed': improved,
        'selected': asdict(chosen) | {'name': chosen.name},
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Run the declared candidates (not yet run) and select per gripper."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--summarise-only', action='store_true')
    arguments = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    tuning = yaml.safe_load(TUNING.read_text(encoding='utf-8'))
    if tuning.get('split') != 'development':
        raise SystemExit('tuning runs on the development split only')
    base_path = REPOSITORY / str(tuning['base_config'])
    base = yaml.safe_load(base_path.read_text(encoding='utf-8'))
    grippers = arguments.gripper or list(tuning['grippers'])
    summary: dict[str, dict[str, object]] = {}
    selection: dict[str, object] = {}
    for gripper in grippers:
        metrics: dict[Candidate, Mapping[str, object]] = {}
        declared = candidates(tuning, gripper)
        for candidate in declared:
            directory = arguments.output / gripper / candidate.name
            if not (directory / 'run.json').exists() and not arguments.summarise_only:
                directory.mkdir(parents=True, exist_ok=True)
                config = directory / 'config.yaml'
                config.write_text(
                    yaml.safe_dump(candidate_config(base, tuning, candidate), sort_keys=False),
                    encoding='utf-8',
                )
                command = [
                    sys.executable,
                    str(HERE / 'benchmark.py'),
                    '--policy',
                    'adaptive',
                    '--split',
                    'development',
                    '--gripper',
                    gripper,
                    '--repetitions',
                    str(tuning['repetitions']),
                    '--config',
                    str(config),
                    '--output',
                    str(directory),
                ]
                print(f'{gripper} {candidate.name}', flush=True)
                subprocess.run(command, check=True)
            if (directory / 'run.json').exists():
                metrics[candidate] = summarise(directory)
                summary[f'{gripper}/{candidate.name}'] = dict(metrics[candidate])
        if len(metrics) == len(declared):
            selection[gripper] = select(declared[0], metrics)
    arguments.output.mkdir(parents=True, exist_ok=True)
    (arguments.output / 'summary.json').write_text(
        json.dumps(summary, indent=2) + '\n', encoding='utf-8'
    )
    (arguments.output / 'selection.json').write_text(
        json.dumps(selection, indent=2) + '\n', encoding='utf-8'
    )
    print(json.dumps(selection, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())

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
Paired, isolated runs of the four policies (05B C16).

**The comparative experiment (E1, E2) is not approved and is refused**
unless an approval file (``experiment-approval/1``) states
``status: approved`` for that condition. Without it, only ``plan`` (write
the pairing plan) and ``--pipeline-check`` (a few development trials to
check that the pipeline works; not evidence, never analysed as a
comparison) run.

Design (protocol sections 2 and 5):

- Conditions: E1 = development split, repetitions 1 and 2 (120 scenarios
  per gripper); E2 = validation split, once (96 per gripper). Repetition 0
  is the history's and is never an evaluation trial; the reserved split
  is never run. D06B (06B C07) = development split, repetition 1 (60 per
  gripper): the development experiment of the revised memory-aware
  controller, run with ``--memory-config`` (selection 2.0.0) and the
  evidence-quality policy; not a comparative evaluation. D06C (06B
  step 3) = development split, repetition 1: the paired development
  evaluation of memory-decided holding effort, with **five** arms, every
  adaptive one on controller 1.1.0 (``adaptive_controllers_interval.yaml``):
  ``conventional``; ``adaptive``; ``adaptive_reduced_hold`` (the
  conventional reduced-hold baseline: 1.1.0 with the hold lowered to the
  initial effort, ``adaptive_controllers_reduced_hold.yaml``, declared
  before any trial); ``adaptive_matched_fixed``; ``memory_aware``
  (selection 3.0.0, policy memory-eligibility/4+evidence-quality+hold,
  and the frozen holding-effort histories ``--hold-history``). Not a
  comparative evaluation.
- Launch groups: one gripper and object. In every group the four policies
  run, **each in its own launch**, on the same scenarios (object,
  placement, offset, load) in the same order, in the declared policy
  order ``conventional, adaptive, adaptive_matched_fixed, memory_aware``.
  The fixed order is the protocol's declaration; separate launches keep
  every policy's simulation state, nodes and sessions apart, so the order
  cannot carry state from one policy to the next. Interleaving per group
  (rather than all trials of one policy first) keeps slow drift of the
  host's load from coinciding with one policy.
- Pairs: (condition, gripper, scenario id); every policy runs the same
  trial id. A pair missing a policy's trial is kept and listed
  (analysis, C17); it stays in that policy's denominator.
- Isolation of history and evaluation: the history is the gripper's
  **frozen** database (``--history gripper=path``; verified, opened
  read-only by the memory-aware policy and by the matched comparator).
  The matched comparator's effort is chosen once from it before the
  first trial (``matched_choice.json``); every group's choice is checked
  against it. Each policy's evaluation trials go to its own audit
  database (``evaluation.sqlite``), never read by memory; the history's
  hash is checked unchanged after every group. Histories are per gripper:
  a gripper's trials never read another gripper's history.
- Frozen inputs (05F C14): an approved run needs ``--manifest``, the
  experiment manifest (``manifest.py``). The history, the eligibility
  policy, the configurations, the scenarios, the task inputs and the code
  are verified against it before the first trial and after the last; any
  difference refuses the run. ``--task-inputs`` (06A) names the condition's
  declared task inputs (default version 1.0.0; E2 needs 2.0.0, which adds
  the validation objects); it must be the manifest's.

Output: ``<output>/<condition>/<gripper>/<policy>/<object>/`` holds the
benchmark's files for one launch group; ``plan.json`` the pairing plan
in its declared order; ``experiment.json`` the run's record.

    python benchmarks/memory_aware_experiment/experiment.py plan \
        --condition E1 --output results/memory_aware_experiment/plan
    ROS_DOMAIN_ID=89 python benchmarks/memory_aware_experiment/experiment.py run \
        --condition E1 --gripper franka_hand \
        --history franka_hand=results/.../franka_hand/experience.sqlite \
        --output results/memory_aware_experiment/check --pipeline-check 2
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType
from typing import Any

from grasping_control.memory.freeze import file_sha256, verify
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, V2_FILE
import yaml

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
EXPERIMENT = 'memory-aware-paired-experiment/1'
APPROVAL_SCHEMA = 'experiment-approval/1'
POLICY_ORDER = ('conventional', 'adaptive', 'adaptive_matched_fixed', 'memory_aware')
REDUCED_HOLD = 'adaptive_reduced_hold'
D06C_ORDER = ('conventional', 'adaptive', REDUCED_HOLD, 'adaptive_matched_fixed', 'memory_aware')
HISTORY_POLICIES = ('adaptive_matched_fixed', 'memory_aware')
CONDITIONS: Mapping[str, tuple[str, tuple[int, ...] | None]] = {
    'E1': ('development', (1, 2)),
    'E2': ('validation', None),
    'D06B': ('development', (1,)),
    'D06C': ('development', (1,)),
}
CONFIG_DIR = REPOSITORY / 'ros2_ws' / 'src' / 'grasping_control' / 'config'
# D06C: every adaptive arm on controller 1.1.0; the reduced-hold arm on its declared variant.
D06C_CONFIGS: Mapping[str, Path] = {
    'adaptive': CONFIG_DIR / 'adaptive_controllers_interval.yaml',
    REDUCED_HOLD: CONFIG_DIR / 'adaptive_controllers_reduced_hold.yaml',
    'adaptive_matched_fixed': CONFIG_DIR / 'adaptive_controllers_interval.yaml',
    'memory_aware': CONFIG_DIR / 'adaptive_controllers_interval.yaml',
}
GRIPPERS = ('franka_hand', 'robotiq_2f85')
TASK_INPUTS = REPOSITORY / 'benchmarks' / 'experience_collection' / 'task_inputs_v1.yaml'


def _load(name: str, path: Path) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _benchmark() -> ModuleType:
    return _load(
        'adaptive_benchmark', REPOSITORY / 'benchmarks' / 'adaptive_grasping' / 'benchmark.py'
    )


def _manifest() -> ModuleType:
    return _load('experiment_manifest', HERE / 'manifest.py')


def arms(condition: str) -> tuple[str, ...]:
    """Return the condition's arms in their declared order."""
    return D06C_ORDER if condition == 'D06C' else POLICY_ORDER


def arm_policy(arm: str) -> str:
    """Return the benchmark policy an arm runs (the reduced-hold arm is adaptive)."""
    return 'adaptive' if arm == REDUCED_HOLD else arm


def arm_config(condition: str, arm: str, default: Path) -> Path:
    """Return the adaptive configuration an arm runs under ``condition``."""
    if condition == 'D06C':
        return D06C_CONFIGS.get(arm, default)
    return default


@dataclass(frozen=True)
class LaunchGroup:
    """One gripper and object: the scenarios every policy runs, in order."""

    condition: str
    gripper: str
    object_name: str
    scenarios: tuple[Scenario, ...]

    def to_record(self) -> dict[str, object]:
        """Return the plan entry."""
        return {
            'condition': self.condition,
            'gripper': self.gripper,
            'object': self.object_name,
            'policies': list(arms(self.condition)),
            'pairs': [s.scenario_id for s in self.scenarios],
        }


def condition_scenarios(condition: str, gripper: str) -> list[Scenario]:
    """Return the condition's scenarios for ``gripper``, in file order."""
    if condition not in CONDITIONS:
        raise SystemExit(f'unknown condition {condition!r}; choose from {sorted(CONDITIONS)}')
    split, repetitions = CONDITIONS[condition]
    chosen = [
        s
        for s in load_scenarios(V2_FILE).scenarios(split)
        if s.gripper == gripper and (repetitions is None or s.repetition in repetitions)
    ]
    if any(s.repetition == 0 and split == 'development' for s in chosen):
        raise AssertionError('history repetition in an evaluation condition')
    return chosen


def plan(condition: str, gripper: str) -> list[LaunchGroup]:
    """Return the launch groups (one per object, in first-appearance order)."""
    groups: dict[str, list[Scenario]] = {}
    for scenario in condition_scenarios(condition, gripper):
        groups.setdefault(scenario.object_name, []).append(scenario)
    return [LaunchGroup(condition, gripper, name, tuple(s)) for name, s in groups.items()]


def pair_key(condition: str, gripper: str, trial_id: str) -> str:
    """Return the key that pairs the four policies' trials of one scenario."""
    return f'{condition}|{gripper}|{trial_id}'


def approved(path: Path | None, condition: str) -> bool:
    """Return whether an approval file approves running ``condition``."""
    if path is None:
        return False
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    return (
        isinstance(data, dict)
        and data.get('schema') == APPROVAL_SCHEMA
        and data.get('status') == 'approved'
        and condition in (data.get('conditions') or ())
    )


def pipeline_subset(groups: Sequence[LaunchGroup], trials: int) -> list[LaunchGroup]:
    """Return the first launch group with its first ``trials`` scenarios (pipeline check)."""
    if not 1 <= trials <= 4:
        raise SystemExit('a pipeline check runs 1 to 4 trials')
    first = groups[0]
    return [
        LaunchGroup(first.condition, first.gripper, first.object_name, first.scenarios[:trials])
    ]


def run(
    condition: str,
    gripper: str,
    history: Path,
    output: Path,
    groups: Sequence[LaunchGroup],
    pipeline_check: bool,
    log: Callable[[str], object] = print,
    eligibility_policy: Path | None = None,
    frozen_inputs: Path | None = None,
    task_inputs: Path = TASK_INPUTS,
    memory_config: Path | None = None,
    hold_histories: Sequence[Path] = (),
) -> dict[str, object]:
    """
    Run every launch group: the condition's arms, each in its own launch.

    ``eligibility_policy`` (05F C12, C15) is the eligibility policy file of
    the arms that read the history (None: memory-eligibility/1): the
    memory-aware arm decides under it, and the matched comparator counts
    successes as it does. ``frozen_inputs`` (05F C14) is the experiment
    manifest: every frozen input is verified against it before the first
    trial and again after the last, and the run is refused on any
    difference. ``task_inputs`` (06A) is the declared task-inputs file of
    the condition (version 2.0.0 for E2, which adds the validation
    objects); with a manifest it must be the frozen one. ``memory_config``
    (06B) is the memory-aware arm's selection configuration (None: 1.0.0);
    with a manifest it must be a frozen one. ``hold_histories`` (D06C only)
    are the memory-aware arm's further frozen holding-effort histories.
    """
    if condition in ('D06B', 'D06C') and (memory_config is None or eligibility_policy is None):
        raise SystemExit(
            f'{condition} runs the revised arm: give --memory-config and --eligibility-policy'
        )
    if (condition == 'D06C') != bool(hold_histories):
        raise SystemExit('D06C, and only D06C, reads hold histories (--hold-history)')
    bench = _benchmark()
    inputs = None
    if frozen_inputs is not None:
        inputs = _manifest().check(
            frozen_inputs,
            history,
            gripper,
            eligibility_policy,
            task_inputs,
            condition,
            memory_config,
            hold_histories,
            sorted(
                {arm_config(condition, a, bench.DEFAULT_ADAPTIVE_CONFIG) for a in arms(condition)}
            ),
        )
    manifest = verify(history)
    holds = {h: verify(h)['sha256'] for h in hold_histories}
    if any(bench._history_gripper(h) != gripper for h in hold_histories):
        raise SystemExit('a hold history serves only its own gripper')
    if bench._history_gripper(history) != gripper:
        raise SystemExit('a history serves only its own gripper: no cross-gripper transfer')
    default = bench.DEFAULT_ADAPTIVE_CONFIG
    config = arm_config(condition, 'adaptive_matched_fixed', default)
    # Once, before any trial; under the supervised policy, successes are
    # counted as the memory-aware arm counts them (05F C15).
    supervised = eligibility_policy is not None
    quality = None
    if eligibility_policy is not None:
        quality = _policy(eligibility_policy).quality  # the matched arm counts as memory does
    choice = bench.matched_choice(history, config, supervised, quality).to_record()
    base = output / condition / gripper
    base.mkdir(parents=True, exist_ok=True)
    (base / 'matched_choice.json').write_text(json.dumps(choice, indent=2) + '\n')
    record: dict[str, object] = {
        'experiment': EXPERIMENT,
        'condition': condition,
        'gripper': gripper,
        'pipeline_check': pipeline_check,
        'note': 'pipeline check: not evidence, not a comparison' if pipeline_check else '',
        'policy_order': list(arms(condition)),
        'adaptive_configs': {
            a: {'path': str(c), 'sha256': file_sha256(c)}
            for a in arms(condition)
            if a != 'conventional'
            for c in (arm_config(condition, a, default),)
        },
        'history': {'path': str(history), 'sha256': manifest['sha256']},
        'hold_histories': [{'path': str(h), 'sha256': d} for h, d in holds.items()],
        'eligibility_policy': None if eligibility_policy is None else str(eligibility_policy),
        'memory_config': None if memory_config is None else str(memory_config),
        'task_inputs': {'path': str(task_inputs), 'sha256': file_sha256(task_inputs)},
        'experiment_manifest': None
        if frozen_inputs is None
        else {'path': str(frozen_inputs), 'content_sha256': inputs},
        'matched_choice': choice,
        'groups': [],
    }
    for group in groups:
        entry: dict[str, object] = {**group.to_record(), 'runs': {}}
        for arm in arms(condition):
            policy = arm_policy(arm)
            directory = base / arm / group.object_name
            reads = policy in HISTORY_POLICIES
            summary = bench.run(
                policy,
                list(group.scenarios),
                directory,
                arm_config(condition, arm, default),
                log=log,
                experience_db=directory / 'evaluation.sqlite',
                history=history if reads else None,
                inputs_path=task_inputs,
                eligibility_policy=eligibility_policy if reads else None,
                memory_config=memory_config if policy == 'memory_aware' else None,
                hold_histories=hold_histories if policy == 'memory_aware' else (),
            )
            if policy == 'adaptive_matched_fixed' and summary['matched'] != choice:
                raise SystemExit('the matched choice changed during the run')
            if file_sha256(history) != manifest['sha256']:
                raise SystemExit(f'{history} changed during the run')
            if any(file_sha256(h) != d for h, d in holds.items()):
                raise SystemExit('a hold history changed during the run')
            runs = entry['runs']
            assert isinstance(runs, dict)
            runs[arm] = {
                'directory': str(directory),
                'trials': summary['trials'],
                'problems': summary['problems'],
                'relaunches': summary['relaunches'],
            }
        groups_record = record['groups']
        assert isinstance(groups_record, list)
        groups_record.append(entry)
    verify(history)
    for h in hold_histories:
        verify(h)
    if frozen_inputs is not None:
        _manifest().check(
            frozen_inputs,
            history,
            gripper,
            eligibility_policy,
            task_inputs,
            condition,
            memory_config,
            hold_histories,
            sorted({arm_config(condition, a, default) for a in arms(condition)}),
        )
    (base / 'experiment.json').write_text(json.dumps(record, indent=2, default=str) + '\n')
    return record


def _policy(path: Path) -> Any:  # noqa: ANN401 (an EligibilityPolicy)
    from grasping_control.memory.eligibility_policy import load_eligibility_policy

    return load_eligibility_policy(path)


def _histories(entries: Sequence[str]) -> dict[str, Path]:
    histories: dict[str, Path] = {}
    for entry in entries:
        gripper, _, path = entry.partition('=')
        if gripper not in GRIPPERS or not path:
            raise SystemExit(f'--history wants gripper=path, not {entry!r}')
        histories[gripper] = Path(path)
    return histories


def _hold_histories(entries: Sequence[str], gripper: str) -> list[Path]:
    """Return the ``gripper=path`` hold histories of ``gripper``, in the given order."""
    chosen = []
    for entry in entries:
        name, _, path = entry.partition('=')
        if name not in GRIPPERS or not path:
            raise SystemExit(f'--hold-history wants gripper=path, not {entry!r}')
        if name == gripper:
            chosen.append(Path(path))
    return chosen


def main(argv: Sequence[str] | None = None) -> int:
    """Write the plan or run a condition."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    commands = parser.add_subparsers(dest='command', required=True)
    planning = commands.add_parser('plan')
    planning.add_argument('--condition', choices=sorted(CONDITIONS), required=True)
    planning.add_argument('--output', type=Path, required=True)
    running = commands.add_parser('run')
    running.add_argument('--condition', choices=sorted(CONDITIONS), required=True)
    running.add_argument('--gripper', choices=GRIPPERS, required=True)
    running.add_argument('--history', action='append', default=[], required=True)
    running.add_argument('--output', type=Path, required=True)
    running.add_argument('--approval', type=Path, default=None)
    running.add_argument('--pipeline-check', type=int, default=None, metavar='TRIALS')
    running.add_argument('--eligibility-policy', type=Path, default=None)
    running.add_argument('--manifest', type=Path, default=None)
    running.add_argument('--task-inputs', type=Path, default=TASK_INPUTS)
    running.add_argument('--memory-config', type=Path, default=None)
    running.add_argument('--hold-history', action='append', default=[])
    args = parser.parse_args(argv)
    if args.command == 'plan':
        args.output.mkdir(parents=True, exist_ok=True)
        all_groups = [g for gripper in GRIPPERS for g in plan(args.condition, gripper)]
        entries = [g.to_record() for g in all_groups]
        path = args.output / f'plan_{args.condition}.json'
        path.write_text(json.dumps({'experiment': EXPERIMENT, 'groups': entries}, indent=1) + '\n')
        pairs = sum(len(g.scenarios) for g in all_groups)
        print(f'{len(entries)} launch groups, {pairs} pairs x {len(arms(args.condition))} arms')
        return 0
    histories = _histories(args.history)
    if args.gripper not in histories:
        raise SystemExit(f'no history for {args.gripper}')
    groups = plan(args.condition, args.gripper)
    check = args.pipeline_check is not None
    if check:
        groups = pipeline_subset(groups, args.pipeline_check)
    elif not approved(args.approval, args.condition):
        raise SystemExit(
            f'condition {args.condition} is not approved: the comparative experiment '
            "needs the project owner's approval file"
        )
    elif args.manifest is None:
        raise SystemExit('an approved run reads only frozen inputs: give --manifest')
    run(
        args.condition,
        args.gripper,
        histories[args.gripper],
        args.output,
        groups,
        check,
        eligibility_policy=args.eligibility_policy,
        frozen_inputs=args.manifest,
        task_inputs=args.task_inputs,
        memory_config=args.memory_config,
        hold_histories=_hold_histories(args.hold_history, args.gripper),
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())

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
Phase timelines of the ROS 2 harness and the aligned headless harness.

Runs development scenarios of scenario set v2 through measure.py's full
ROS 2 and MuJoCo loop, recording the simulation time at which each phase
of a trial starts and ends: the reset and settle, the application's trial
(open and grasp commands, as the gateway runs them), the support removal
and the load. The evaluator's calls are timed with the latest object
odometry stamp, so each time is simulation time (the clock the physics
runs on). The headless timeline (benchmarks/ros_retention/headless.py,
``run_trial_v2``) is computed from its fixed durations for the same
scenarios. Writes timeline.jsonl and timeline_summary.json. Evaluation
data only: nothing here is handed to the application.

    ROS_DOMAIN_ID=86 python benchmarks/headless_vs_ros/timeline.py \
        --load down_5n --repetitions 1 --output results/headless_vs_ros/timeline
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import json
import os
from pathlib import Path
import statistics
import sys
from typing import Any

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ros_retention'))
from grasping_control.application.conventional import ConventionalController  # noqa: E402
from grasping_simulation.experimental_scenarios import load_scenarios, Scenario, V2_FILE  # noqa: E402
from grasping_simulation.ros_evaluation import LOAD_MARGIN_S, RosEvaluator  # noqa: E402
import headless  # noqa: E402  (benchmarks/ros_retention/headless.py)
import measure  # noqa: E402  (benchmarks/ros_retention/measure.py)

PHASES = ('reset', 'settle', 'application', 'remove_support', 'apply_load')


class PhaseClock:
    """Record the simulation time around evaluator and application calls."""

    def __init__(self) -> None:
        """Start with no trials."""
        self.evaluator: RosEvaluator | None = None
        self.current: dict[str, Any] = {}
        self.trials: list[dict[str, Any]] = []

    def now(self) -> float | None:
        """Return the latest object odometry stamp (simulation time), if any."""
        if self.evaluator is None:
            return None
        sample = self.evaluator.latest()
        return None if sample is None else float(sample.stamp)

    def wrap(self, owner: type, name: str, phase: str) -> None:
        """Replace ``owner.name`` with a version that records ``phase``."""
        original: Callable[..., Any] = getattr(owner, name)
        clock = self

        def timed(instance: object, *args: Any, **kwargs: Any) -> Any:  # noqa: ANN401
            if isinstance(instance, RosEvaluator):
                clock.evaluator = instance
            if phase == 'reset':
                clock.current = {}
                clock.trials.append(clock.current)
            before = clock.now()
            result = original(instance, *args, **kwargs)
            clock.current[phase] = (before, clock.now())
            if phase == 'application':
                clock.current['trial_id'] = args[0].trial_id if args else None
            return result

        setattr(owner, name, timed)


def ros_timeline(phases: dict[str, Any]) -> dict[str, float | None]:
    """Return the durations (s, simulation time) between a trial's phases."""

    def span(first: str, end: int, last: str, start: int) -> float | None:
        a, b = phases.get(first), phases.get(last)
        if a is None or b is None or a[end] is None or b[start] is None:
            return None
        return float(b[start] - a[end])

    return {
        'settle_s': span('settle', 0, 'settle', 1),
        'application_s': span('application', 0, 'application', 1),
        'grasp_end_to_support_removed_s': span('application', 1, 'remove_support', 1),
        'support_removed_to_load_start_s': span('remove_support', 1, 'apply_load', 0),
        'grasp_end_to_load_start_s': span('application', 1, 'apply_load', 0),
    }


def headless_timeline(scenario: Scenario, window_s: float) -> dict[str, float]:
    """Return the same durations for ``run_trial_v2`` (fixed by construction)."""
    trial, _ = headless.headless_trial(scenario)
    settings = headless.SETTINGS[scenario.gripper]
    # run_trial_v2 starts the opening from the scene's start position; the
    # opening's length depends on it, the closing's does not.
    closing = abs(trial.target - trial.opened) / trial.speed
    return {
        'settle_s': headless.SETTLE_S,
        'closing_and_window_s': closing + settings.observation_window_s,
        'observation_window_s': settings.observation_window_s,
        'grasp_end_to_support_removed_s': 0.0,
        'support_removed_to_load_start_s': 0.0,
        'grasp_end_to_load_start_s': 0.0,
        'load_s': window_s + LOAD_MARGIN_S,
    }


def summarise(values: Sequence[float | None]) -> dict[str, float | int] | None:
    """Return the median, minimum and maximum of the values that exist."""
    present = [v for v in values if v is not None]
    if not present:
        return None
    return {
        'trials': len(present),
        'median': statistics.median(present),
        'min': min(present),
        'max': max(present),
    }


def main(argv: Sequence[str] | None = None) -> int:
    """Parse the arguments, run the trials and write the timelines."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--object', action='append', default=[])
    parser.add_argument('--load', action='append', default=[])
    parser.add_argument('--repetitions', type=int, default=None)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    scenarios = load_scenarios(V2_FILE)
    # Development split only.
    chosen = measure.select(
        scenarios,
        ['development'],
        arguments.gripper,
        arguments.object,
        arguments.load,
        arguments.repetitions,
    )
    clock = PhaseClock()
    clock.wrap(RosEvaluator, 'reset', 'reset')
    clock.wrap(RosEvaluator, 'settle', 'settle')
    clock.wrap(RosEvaluator, 'remove_support', 'remove_support')
    clock.wrap(RosEvaluator, 'apply_load', 'apply_load')
    clock.wrap(ConventionalController, 'run', 'application')
    output: Path = arguments.output
    summary = measure.run(chosen, scenarios, output, scenario_file=V2_FILE)
    rows = []
    for scenario, phases in zip(chosen, clock.trials, strict=True):
        assert phases.get('trial_id') == headless.trial_id(scenario)
        rows.append(
            {
                'trial_id': phases['trial_id'],
                'gripper': scenario.gripper,
                'object_name': scenario.object_name,
                'phases': {p: phases.get(p) for p in PHASES},
                'ros2': ros_timeline(phases),
                'headless': headless_timeline(scenario, float(scenarios.retention['window_s'])),
            }
        )
    with (output / 'timeline.jsonl').open('w', encoding='utf-8') as stream:
        for row in rows:
            stream.write(json.dumps(row) + '\n')
    result: dict[str, Any] = {'problems': summary['problems'], 'grippers': {}}
    for gripper in sorted({row['gripper'] for row in rows}):
        mine = [row for row in rows if row['gripper'] == gripper]
        result['grippers'][gripper] = {
            'ros2': {
                key: summarise([row['ros2'][key] for row in mine]) for key in mine[0]['ros2']
            },
            'headless': {
                key: summarise([row['headless'][key] for row in mine])
                for key in mine[0]['headless']
            },
        }
    (output / 'timeline_summary.json').write_text(
        json.dumps(result, indent=2) + '\n', encoding='utf-8'
    )
    print(json.dumps(result['grippers'], indent=1))
    return 1 if summary['problems'] else 0


if __name__ == '__main__':
    sys.exit(main())

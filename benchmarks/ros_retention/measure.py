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
Measure grasp retention through the full ROS 2 and MuJoCo loop.

For each scenario of the experimental set (experimental_scenarios_v1.yaml;
development and validation splits only, never the reserved one) this
harness launches the simulated gripper with the gateway and the evaluator
tools (gripper_control.launch.py ... evaluator_tools:=true) and runs one
trial in two strictly separate roles:

**Application** (``retention_application`` node): the frozen conventional
controller (grasping_control.application.conventional) on a gripper
session over the gateway, exactly as the ``conventional_grasp`` node runs
it, with the object category the task declares (from the object's nominal
width). Its records (``application.jsonl``) are written by the
application's own recorder and contain only what the application observed.

**Evaluator** (``retention_evaluator`` node, grasping_simulation.ros_evaluation):
places the object (scenario offset) and restores the support before the
trial; after the controller's trial has ended (grip kept, target still
commanded), removes the support, applies the scenario's load for the
retention window, measures the object's displacement from
``/evaluator/object_odometry`` and labels it with the evaluator's criterion
(grasping_simulation.evaluation, unchanged). Its records
(``evaluation.jsonl``) are joined to the application's by trial id only,
offline.

No evaluator measurement or label is passed to the application: the
controller's trial is complete and recorded before the evaluator measures,
and nothing from the evaluator reaches the controller, the session or the
application recorder. The release that ends each trial is sent through the
application's session (the task asks for it once the evaluation is done).

Needs the workspace built and sourced and the dev virtualenv; use a ROS
domain of its own:

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=77 python benchmarks/ros_retention/measure.py --split validation

Results go to results/ros_retention/<run>/ (application.jsonl,
evaluation.jsonl, run.json).
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from grasping_control.application.conventional import ConventionalController, ConventionalTrial
from grasping_control.application.grippers import create_session
from grasping_control.application.node import wait_until_ready
from grasping_control.application.profiles import load_profiles, ProfileSet
from grasping_control.application.recording import run_metadata, TrialRecorder
from grasping_control.application.records import ExecutionStatus
from grasping_control.application.ros import bind_session, GatewayTransport, JointStateSource
from grasping_control.application.selection import TaskContext
from grasping_control.application.session import GripperSession
from grasping_control.application.state import SessionState
from grasping_control.capabilities import load_capabilities
from grasping_simulation import scenes
from grasping_simulation.evaluation import (
    EvaluationRecord,
    label_retention,
    RetentionCriteria,
)
from grasping_simulation.experimental_scenarios import (
    DEFAULT_FILE as SCENARIO_FILE,
)
from grasping_simulation.experimental_scenarios import (
    load_scenarios,
    Scenario,
    ScenarioSet,
)
from grasping_simulation.ros_evaluation import LoadMeasurement, RosEvaluator
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import try_shutdown

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
DEFAULT_OUTPUT = REPOSITORY / 'results' / 'ros_retention'
SPLITS = ('development', 'validation')
BACKEND = 'trajectory'  # the force_pid models: the frozen profiles' backend
# Categories the task declares from the object's nominal width (the
# profile file's category descriptions), m.
CATEGORY_WIDTHS = (('small', 0.040), ('medium', 0.060), ('large', 0.075))
SETTLE_S = 0.5  # simulation time for the placed object to come to rest
STARTUP_TIMEOUT_S = 90.0
RELEASE_TIMEOUT_S = 15.0
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]


def declared_category(width_m: float) -> str:
    """Return the category a task declares for an object of ``width_m``."""
    for category, limit in CATEGORY_WIDTHS:
        if width_m <= limit + 1e-9:
            return category
    return ''  # undeclared: the profile file's fallback


def trial_id(scenario: Scenario) -> str:
    """Return the trial id of ``scenario`` (command ids are derived from it)."""
    return scenario.scenario_id.replace('/', '-')


@dataclass
class Roles:
    """The two roles of one launch: application and evaluator, separate nodes."""

    application: Node
    session: GripperSession
    controller: ConventionalController
    evaluator_node: Node
    evaluator: RosEvaluator
    executors: tuple[SingleThreadedExecutor, SingleThreadedExecutor]
    threads: tuple[threading.Thread, threading.Thread]

    def close(self) -> None:
        """Stop spinning and destroy both nodes."""
        for executor in self.executors:
            executor.shutdown(timeout_sec=1.0)
        for thread in self.threads:
            thread.join(timeout=2.0)
        self.application.destroy_node()  # type: ignore[no-untyped-call]
        self.evaluator_node.destroy_node()  # type: ignore[no-untyped-call]


def start_roles(gripper: str, object_name: str, profiles: ProfileSet) -> Roles:
    """Create the application and evaluator nodes for a launched simulation."""
    catalog = load_capabilities()
    application = rclpy.create_node('retention_application', parameter_overrides=[SIM_TIME])
    transport = GatewayTransport(application)
    source = JointStateSource(application)
    session = create_session(catalog, gripper, BACKEND, transport, source)
    bind_session(application, session)
    evaluator_node = rclpy.create_node('retention_evaluator')
    evaluator = RosEvaluator(
        evaluator_node, scenes.pedestal_height(gripper, object_name), spin=False
    )
    executors = (SingleThreadedExecutor(), SingleThreadedExecutor())
    executors[0].add_node(application)
    executors[1].add_node(evaluator_node)
    threads = (
        threading.Thread(target=executors[0].spin, daemon=True),
        threading.Thread(target=executors[1].spin, daemon=True),
    )
    for thread in threads:
        thread.start()
    roles = Roles(
        application,
        session,
        ConventionalController(session, profiles),
        evaluator_node,
        evaluator,
        executors,
        threads,
    )
    why = wait_until_ready(transport, session, STARTUP_TIMEOUT_S)
    if why:
        roles.close()
        raise TimeoutError(f'application not ready: {why}')
    evaluator.wait_ready(STARTUP_TIMEOUT_S)
    return roles


def application_subscriptions(roles: Roles) -> list[str]:
    """Return the topics the application node subscribes to (for the boundary check)."""
    node = roles.application
    found = node.get_subscriber_names_and_types_by_node(node.get_name(), node.get_namespace())
    return sorted(name for name, _ in found)


def release(session: GripperSession) -> str:
    """End the trial: release through the application's session ('' if done)."""
    if session.state.state is SessionState.RECOVERY_REQUIRED:
        try:
            session.recover('evaluation finished; releasing for the next trial')
        except Exception as error:
            return f'recover: {error}'
    try:
        handle = session.release()
    except Exception as error:
        return f'release refused: {error}'
    deadline = time.monotonic() + RELEASE_TIMEOUT_S
    while not handle.done() and time.monotonic() < deadline:
        time.sleep(0.05)
    result = handle.result()
    if result is None:
        return 'release: no result'
    if result.status is ExecutionStatus.SUCCEEDED:
        return ''
    return f'release: {result.status.value}'


def evaluate(
    roles: Roles, scenario: Scenario, criteria: RetentionCriteria
) -> tuple[LoadMeasurement, float]:
    """Remove the support and apply the scenario's load; return it and the drift."""
    evaluator = roles.evaluator
    before = evaluator.latest()
    assert before is not None
    evaluator.remove_support()
    measurement = evaluator.apply_load(scenario.load.force_n, criteria.window_s)
    drift = float(np.linalg.norm(measurement.start.position - before.position))
    return measurement, drift


def run_scenario(
    roles: Roles,
    scenario: Scenario,
    criteria: RetentionCriteria,
    recorder: TrialRecorder,
) -> tuple[ConventionalTrial, EvaluationRecord, str]:
    """Run one trial: place, application grasp, evaluation, release."""
    grasp_point = scenes.GRIPPERS[scenario.gripper].grasp_height
    placed = (scenario.offset_m[0], scenario.offset_m[1], grasp_point)
    roles.evaluator.reset(placed)
    rest = roles.evaluator.settle(SETTLE_S)
    width = scenes.find_object(scenario.object_name).width
    context = TaskContext(
        trial_id(scenario),
        object_category=declared_category(width) or None,
        release_after=False,  # released after the evaluation, below
    )
    # Application: the frozen controller's trial, recorded on its own.
    trial = roles.controller.run(context)
    recorder.write(trial)
    # Evaluator: ground truth, never handed to the application.
    held = roles.evaluator.latest()
    assert held is not None
    measurement, removal_drift = evaluate(roles, scenario, criteria)
    label = label_retention(measurement.displacement_m, criteria)
    if not measurement.applied:
        label = label_retention(None, criteria)
    evaluation = EvaluationRecord(
        trial_id=context.trial_id,
        gripper=scenario.gripper,
        backend=BACKEND,
        object_name=scenario.object_name,
        label=label,
        criteria=criteria,
        measurements={
            'displacement_under_load_m': measurement.displacement_m,
            'displacement_before_load_m': float(np.linalg.norm(held.position - rest.position)),
            'drift_at_support_removal_m': removal_drift,
            'placement_error_m': float(np.linalg.norm(rest.position - np.array(placed))),
            'load_fx_n': scenario.load.force_n[0],
            'load_fy_n': scenario.load.force_n[1],
            'load_fz_n': scenario.load.force_n[2],
            'load_window_s': measurement.end.stamp - measurement.start.stamp,
        },
        source='evaluator:ros2',
    )
    problem = release(roles.session)
    return trial, evaluation, problem


@contextmanager
def simulation(gripper: str, object_name: str, log: Path) -> Iterator[subprocess.Popen[bytes]]:
    """Launch the gripper, gateway and evaluator tools; stop them afterwards."""
    with log.open('ab') as stream:
        process = subprocess.Popen(
            [
                'ros2',
                'launch',
                'grasping_control',
                'gripper_control.launch.py',
                f'system:={gripper}',
                f'object:={object_name}',
                'evaluator_tools:=true',
            ],
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            yield process
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def criteria_of(scenarios: ScenarioSet, scenario: Scenario) -> RetentionCriteria:
    """Return the retention criterion with the scenario's load magnitude."""
    magnitude = float(np.linalg.norm(scenario.load.force_n))
    return RetentionCriteria(
        max_displacement_m=float(scenarios.retention['max_displacement_m']),
        window_s=float(scenarios.retention['window_s']),
        load_n=magnitude,
    )


def select(
    scenarios: ScenarioSet,
    splits: Sequence[str],
    grippers: Sequence[str],
    objects: Sequence[str],
    loads: Sequence[str],
    repetitions: int | None,
) -> list[Scenario]:
    """Return the scenarios to run (development and validation only)."""
    chosen = []
    for split in splits:
        if split not in SPLITS:
            raise SystemExit(f'split {split!r} is not run here; choose from {SPLITS}')
        for scenario in scenarios.scenarios(split):
            if grippers and scenario.gripper not in grippers:
                continue
            if objects and scenario.object_name not in objects:
                continue
            if loads and scenario.load.name not in loads:
                continue
            if repetitions is not None and scenario.repetition >= repetitions:
                continue
            chosen.append(scenario)
    return chosen


def run(
    chosen: Sequence[Scenario], scenarios: ScenarioSet, output: Path, log: object = print
) -> dict[str, object]:
    """Run ``chosen`` (grouped by gripper and object, one launch each)."""
    assert callable(log)
    output.mkdir(parents=True, exist_ok=True)
    catalog = load_capabilities()
    profiles = load_profiles(catalog)
    if profiles.status != 'frozen':
        raise SystemExit(f'the profile file is {profiles.status!r}, not frozen')
    metadata = run_metadata(
        [Path(profiles.source), Path(SCENARIO_FILE)],
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={'harness': 'benchmarks/ros_retention/measure.py', 'role': 'application'},
    )
    recorder = TrialRecorder(output / 'application.jsonl', metadata)
    evaluation_file = output / 'evaluation.jsonl'
    groups: dict[tuple[str, str], list[Scenario]] = {}
    for scenario in chosen:
        groups.setdefault((scenario.gripper, scenario.object_name), []).append(scenario)
    problems: list[str] = []
    boundary: dict[str, list[str]] = {}
    rclpy.init()
    try:
        for (gripper, object_name), group in groups.items():
            with simulation(gripper, object_name, output / 'launch.log'):
                roles = start_roles(gripper, object_name, profiles)
                try:
                    boundary[f'{gripper}/{object_name}'] = application_subscriptions(roles)
                    for scenario in group:
                        trial, evaluation, problem = run_scenario(
                            roles, scenario, criteria_of(scenarios, scenario), recorder
                        )
                        with evaluation_file.open('a', encoding='utf-8') as stream:
                            stream.write(evaluation.to_json() + '\n')
                        outcome = trial.record.outcome
                        log(
                            f'{evaluation.trial_id}: application '
                            f'{"none" if outcome is None else outcome.label.value}; evaluator '
                            f'{evaluation.label.value} '
                            f'({evaluation.measurements["displacement_under_load_m"]:.5f} m)'
                            + (f'; {problem}' if problem else '')
                        )
                        if problem:
                            problems.append(f'{evaluation.trial_id}: {problem}')
                            break  # relaunch for the next group; the rest is not run
                finally:
                    roles.close()
    finally:
        try_shutdown()
    summary: dict[str, object] = {
        'scenario_set': scenarios.version,
        'profiles_sha256': profiles.sha256,
        'trials': len(chosen),
        'problems': problems,
        'application_subscriptions': boundary,
    }
    (output / 'run.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    return summary


def main(argv: Sequence[str] | None = None) -> int:
    """Parse the arguments and run."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--split', action='append', choices=SPLITS, required=True)
    parser.add_argument('--gripper', action='append', default=[])
    parser.add_argument('--object', action='append', default=[])
    parser.add_argument('--load', action='append', default=[])
    parser.add_argument('--repetitions', type=int, default=None)
    parser.add_argument('--output', type=Path, default=None)
    arguments = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    scenarios = load_scenarios()
    chosen = select(
        scenarios,
        arguments.split,
        arguments.gripper,
        arguments.object,
        arguments.load,
        arguments.repetitions,
    )
    output = arguments.output or DEFAULT_OUTPUT / '_'.join(arguments.split)
    summary = run(chosen, scenarios, output)
    print(json.dumps({k: v for k, v in summary.items() if k != 'application_subscriptions'}))
    return 1 if summary['problems'] else 0


if __name__ == '__main__':
    sys.exit(main())

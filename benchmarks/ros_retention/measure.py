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

For each scenario of the experimental set (``--scenarios v1``, the default:
experimental_scenarios_v1.yaml; ``--scenarios v2``:
experimental_scenarios_v2.yaml; development and validation splits only,
never the reserved one) this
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
(grasping_simulation.evaluation). Its records (``evaluation.jsonl``) are
joined to the application's by trial id only, offline.

With v1 the evaluator labels with criterion v1 (``evaluation.jsonl``). With
v2 it uses the anchored support, also measures the rest pose (motion during
the settle, tilt) and the object after the load (``post_load_s`` after the
wrench ends), and classifies with criterion v2 (``evaluation_v2.jsonl``);
the same measurements also get a v1 label in a separate file
(``evaluation_v1.jsonl``), so the two criteria can be compared on the same
trials.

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
from collections import deque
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
from grasping_simulation import evaluation as ev
from grasping_simulation import scenes
from grasping_simulation.evaluation import (
    EvaluationRecord,
    EvaluationRecordV2,
    label_retention,
    RetentionCriteria,
    RetentionCriteriaV2,
)
from grasping_simulation.experimental_scenarios import (
    DEFAULT_FILE as SCENARIO_FILE,
)
from grasping_simulation.experimental_scenarios import (
    load_scenarios,
    Scenario,
    ScenarioSet,
    V2_FILE,
)
from grasping_simulation.ros_evaluation import LOAD_MARGIN_S, LoadMeasurement, RosEvaluator
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import JointState

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parents[1]
DEFAULT_OUTPUT = REPOSITORY / 'results' / 'ros_retention'
SPLITS = ('development', 'validation')
BACKEND = 'trajectory'  # the force_pid models: the frozen profiles' backend
# Categories the task declares from the object's nominal width (the
# profile file's category descriptions), m.
CATEGORY_WIDTHS = (('small', 0.040), ('medium', 0.060), ('large', 0.075))
SETTLE_S = 0.5  # simulation time for the placed object to come to rest
RESET_SKIP_S = 0.1  # s of the settle not counted in the rest motion (v2)
STARTUP_TIMEOUT_S = 90.0
RELEASE_TIMEOUT_S = 15.0
SIM_TIME = Parameter('use_sim_time', value=True)  # type: ignore[no-untyped-call]
SCENARIO_FILES = {'v1': SCENARIO_FILE, 'v2': V2_FILE}


def declared_category(width_m: float) -> str:
    """Return the category a task declares for an object of ``width_m``."""
    for category, limit in CATEGORY_WIDTHS:
        if width_m <= limit + 1e-9:
            return category
    return ''  # undeclared: the profile file's fallback


def trial_id(scenario: Scenario) -> str:
    """Return the trial id of ``scenario`` (command ids are derived from it)."""
    return scenario.scenario_id.replace('/', '-')


ACTUATOR_STATES = '/evaluator/mujoco_actuators_states'


class JointMonitor:
    """
    The gripper's joint positions from the evaluator's actuator states.

    Evaluator only (simulator ground truth): records, per message, how far
    the gripper's interface joints lie outside their MuJoCo range.
    """

    def __init__(self, node: Node, gripper: str) -> None:
        """Subscribe on the evaluator's ``node`` for ``gripper``'s joints."""
        self._ranges = scenes.joint_ranges(gripper)
        self._lock = threading.Lock()
        self._excursions: deque[tuple[float, float]] = deque(maxlen=50000)
        node.create_subscription(JointState, ACTUATOR_STATES, self._on_state, 100)

    def _on_state(self, message: JointState) -> None:
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        worst = 0.0
        for name, position in zip(message.name, message.position, strict=False):
            if name in self._ranges:
                worst = max(worst, ev.joint_excursion(float(position), *self._ranges[name]))
        with self._lock:
            self._excursions.append((stamp, worst))

    def largest_between(self, start: float, end: float) -> float | None:
        """Return the largest excursion with stamps in ``[start, end]`` (None if none)."""
        with self._lock:
            found = [value for stamp, value in self._excursions if start <= stamp <= end]
        return max(found) if found else None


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
    joints: JointMonitor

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
    joints = JointMonitor(evaluator_node, gripper)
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
        joints,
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


def tilt_deg(wxyz: np.ndarray) -> float:  # type: ignore[type-arg]
    """Return the angle (degrees) between a body's z axis and the world's."""
    _, x, y, _ = (float(value) for value in wxyz)
    return float(np.degrees(np.arccos(np.clip(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0))))


@dataclass(frozen=True)
class Phases:
    """The evaluator's per-phase measurements of one trial (criterion v2 names)."""

    measurements: dict[str, float | None]
    load: LoadMeasurement


def run_scenario(
    roles: Roles,
    scenario: Scenario,
    criteria: RetentionCriteria,
    recorder: TrialRecorder,
    criteria_v2: RetentionCriteriaV2 | None = None,
) -> tuple[ConventionalTrial, EvaluationRecord, EvaluationRecordV2 | None, str]:
    """
    Run one trial: place, application grasp, evaluation, release.

    Returns the v1 evaluation and, with ``criteria_v2``, the v2 one; both
    from the same measurements.
    """
    grasp_point = scenes.GRIPPERS[scenario.gripper].grasp_height
    placed = (scenario.offset_m[0], scenario.offset_m[1], grasp_point)
    roles.evaluator.reset(placed)
    reset = roles.evaluator.latest()
    assert reset is not None
    rest = roles.evaluator.settle(SETTLE_S)
    # Rest motion is measured from RESET_SKIP_S after the reset request, so
    # that poses published before the reset took effect are not counted.
    settle = roles.evaluator.samples_between(reset.stamp + RESET_SKIP_S, rest.stamp)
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
    after: float | None = None
    if criteria_v2 is not None:
        # After the load: the wrench ends LOAD_MARGIN_S after the window.
        ended = measurement.start.stamp + criteria_v2.window_s + LOAD_MARGIN_S
        try:
            sample = roles.evaluator.wait_until(ended + criteria_v2.post_load_s, timeout=30.0)
            after = float(np.linalg.norm(sample.position - measurement.start.position))
        except TimeoutError:
            after = None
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
    evaluation_v2 = None
    if criteria_v2 is not None:
        first = settle[0] if settle else rest
        phases: dict[str, float | None] = {
            ev.PLACEMENT_ERROR: float(np.linalg.norm(rest.position - np.array(placed))),
            ev.PLACEMENT_TILT: tilt_deg(rest.orientation),
            ev.REST_MOTION: max(
                (float(np.linalg.norm(s.position - first.position)) for s in settle),
                default=0.0,
            ),
            ev.GRASP_DISPLACEMENT: float(np.linalg.norm(held.position - rest.position)),
            ev.REMOVAL_DISPLACEMENT: removal_drift,
            ev.LOAD_DISPLACEMENT: measurement.displacement_m,
            ev.POST_LOAD_DISPLACEMENT: after,
            ev.LOAD_APPLIED: 1.0 if measurement.applied else 0.0,
            ev.LOAD_WINDOW: measurement.end.stamp - measurement.start.stamp,
            ev.GRASP_PEAK_SPEED: ev.peak_speed(
                [
                    (sample.stamp, tuple(sample.position))
                    for sample in roles.evaluator.samples_between(rest.stamp, held.stamp)
                ]
            ),
            ev.GRASP_JOINT_EXCURSION: roles.joints.largest_between(rest.stamp, held.stamp),
        }
        result = ev.classify_retention_v2(phases, criteria_v2)
        evaluation_v2 = EvaluationRecordV2(
            trial_id=context.trial_id,
            gripper=scenario.gripper,
            backend=BACKEND,
            object_name=scenario.object_name,
            classification=result.classification,
            reason=result.reason,
            criteria=criteria_v2,
            measurements={
                **phases,
                'load_fx_n': scenario.load.force_n[0],
                'load_fy_n': scenario.load.force_n[1],
                'load_fz_n': scenario.load.force_n[2],
                'held_dx_m': float(held.position[0] - rest.position[0]),
                'held_dy_m': float(held.position[1] - rest.position[1]),
                'held_dz_m': float(held.position[2] - rest.position[2]),
            },
            source='evaluator:ros2',
        )
    problem = release(roles.session)
    return trial, evaluation, evaluation_v2, problem


@contextmanager
def simulation(
    gripper: str,
    object_name: str,
    log: Path,
    support: str = 'free',
    arguments: Sequence[str] = (),
) -> Iterator[subprocess.Popen[bytes]]:
    """
    Launch the gripper, gateway and evaluator tools; stop them afterwards.

    ``arguments`` are extra ``name:=value`` launch arguments (none by default).
    """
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
                f'support:={support}',
                *arguments,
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
    """Return retention criterion v1 with the scenario's load magnitude."""
    magnitude = float(np.linalg.norm(scenario.load.force_n))
    retention = scenarios.retention
    return RetentionCriteria(
        # A v2 scenario set gives v1's threshold as its load tolerance.
        max_displacement_m=float(
            retention.get('max_displacement_m', retention.get('max_load_displacement_m', 0.0))
        ),
        window_s=float(retention['window_s']),
        load_n=magnitude,
    )


def criteria_v2_of(scenarios: ScenarioSet, scenario: Scenario) -> RetentionCriteriaV2 | None:
    """Return retention criterion v2 for a v2 scenario set (None for v1)."""
    if scenarios.retention_rule != ev.EVALUATION_RULE_VERSION_V2:
        return None
    magnitude = float(np.linalg.norm(scenario.load.force_n))
    return RetentionCriteriaV2(**dict(scenarios.retention), load_n=magnitude)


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
    chosen: Sequence[Scenario],
    scenarios: ScenarioSet,
    output: Path,
    log: object = print,
    scenario_file: Path = SCENARIO_FILE,
) -> dict[str, object]:
    """Run ``chosen`` (grouped by gripper and object, one launch each)."""
    assert callable(log)
    output.mkdir(parents=True, exist_ok=True)
    catalog = load_capabilities()
    profiles = load_profiles(catalog)
    if profiles.status != 'frozen':
        raise SystemExit(f'the profile file is {profiles.status!r}, not frozen')
    metadata = run_metadata(
        [Path(profiles.source), Path(scenario_file)],
        seed=scenarios.seed,
        repository=REPOSITORY,
        extra={'harness': 'benchmarks/ros_retention/measure.py', 'role': 'application'},
    )
    recorder = TrialRecorder(output / 'application.jsonl', metadata)
    v2 = scenarios.retention_rule == ev.EVALUATION_RULE_VERSION_V2
    # v2 runs keep the two criteria's records in separate files.
    evaluation_file = output / ('evaluation_v1.jsonl' if v2 else 'evaluation.jsonl')
    evaluation_v2_file = output / 'evaluation_v2.jsonl'
    groups: dict[tuple[str, str], list[Scenario]] = {}
    for scenario in chosen:
        groups.setdefault((scenario.gripper, scenario.object_name), []).append(scenario)
    problems: list[str] = []
    boundary: dict[str, list[str]] = {}
    rclpy.init()
    try:
        for (gripper, object_name), group in groups.items():
            with simulation(gripper, object_name, output / 'launch.log', scenarios.support):
                roles = start_roles(gripper, object_name, profiles)
                try:
                    boundary[f'{gripper}/{object_name}'] = application_subscriptions(roles)
                    for scenario in group:
                        trial, evaluation, evaluation_v2, problem = run_scenario(
                            roles,
                            scenario,
                            criteria_of(scenarios, scenario),
                            recorder,
                            criteria_v2_of(scenarios, scenario),
                        )
                        with evaluation_file.open('a', encoding='utf-8') as stream:
                            stream.write(evaluation.to_json() + '\n')
                        v2_label = ''
                        if evaluation_v2 is not None:
                            with evaluation_v2_file.open('a', encoding='utf-8') as stream:
                                stream.write(evaluation_v2.to_json() + '\n')
                            v2_label = f'; v2 {evaluation_v2.classification.value}'
                        outcome = trial.record.outcome
                        log(
                            f'{evaluation.trial_id}: application '
                            f'{"none" if outcome is None else outcome.label.value}; evaluator '
                            f'v1 {evaluation.label.value} '
                            f'({evaluation.measurements["displacement_under_load_m"]:.5f} m)'
                            + v2_label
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
        'support': scenarios.support,
        'retention_rule': scenarios.retention_rule,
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
    parser.add_argument('--scenarios', choices=sorted(SCENARIO_FILES), default='v1')
    arguments = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    scenario_file = SCENARIO_FILES[arguments.scenarios]
    scenarios = load_scenarios(scenario_file)
    chosen = select(
        scenarios,
        arguments.split,
        arguments.gripper,
        arguments.object,
        arguments.load,
        arguments.repetitions,
    )
    output = arguments.output or DEFAULT_OUTPUT / '_'.join(arguments.split)
    summary = run(chosen, scenarios, output, scenario_file=scenario_file)
    print(json.dumps({k: v for k, v in summary.items() if k != 'application_subscriptions'}))
    return 1 if summary['problems'] else 0


if __name__ == '__main__':
    sys.exit(main())

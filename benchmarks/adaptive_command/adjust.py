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
Measure mid-grasp effort and speed adjustment (assignment 04A, experimental).

Not a supported operation and no safety claim: this measures whether the
effort limit and the reference speed can be changed while the simulated
force_pid grippers move or hold an object, and what the change does. It
reuses the 03D controller-stop harness (benchmarks/controller_stop/stop.py:
launch with the gateway, the evaluator tools and an anchored support;
development object ``cylinder_d30``; the frozen profile's grasp command).

Two mechanisms:

- ``regoal``: a new gateway goal (same target, new speed or effort). This
  is the supported path: the gateway preempts the active goal, sets the new
  effort limit, and sends a new trajectory, which joint_trajectory_controller
  starts from the measured position (closed-loop control), so the
  reference first steps back to where the fingers are;
- ``clamp``: the experimental grasping_simulation.experimental_adjust,
  which sets only the PID output clamp; the active reference is unchanged.
  It bypasses the gateway's arbitration.

Cases, each ``--repetitions`` times per gripper:

- ``hold_{regoal,clamp}_{down,up}``: the grasp completed and the support
  removed (the object held against gravity alone); 1 s later the effort
  limit changes to half (down) or twice (up, at most the configured
  maximum) the frozen effort. No external load is applied: the evaluator's
  load (mujoco_ros2_control's ExternalWrenchPlugin 0.1.4) blocks the
  simulation node's executor for the wrench duration (its service callback
  sleeps), so neither the gateway nor the prototype can set the effort
  limit while it acts (both time out);
- ``contact_regoal_up``: at first contact during the grasp (the joint slows
  below a fifth of the commanded speed after exceeding half of it), a new
  goal with twice the effort;
- ``free_regoal_speed``: the object moved away; closing towards the fully
  closed position, at 40 % of the ramp a new goal with half the speed.

From ``/evaluator/mujoco_actuators_states`` (simulator ground truth, the
experiment's own reading; the force is the actuated joint's share, half the
actuator force) it records 0.5 s before to 2 s after each request and
reports: the request's wall-clock answer time; the force before; the
smallest and largest force after the request relative to the new limit's
share (dip, overshoot); the simulation time until the force stays within
5 % of the new limit's share; finger travel towards open (unintended
opening) and in the closing direction; for the speed case the median
speed over 0.05 s before and 0.1-0.3 s after, and the time to reach the new speed within 20 %;
the object's displacement; and how the goals ended.

    ROS_DOMAIN_ID=86 python benchmarks/adaptive_command/adjust.py --output results/adaptive_command
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import statistics
import sys
import time

from grasping_control.limits import load_limits
from grasping_simulation import scenes
from grasping_simulation.experimental_adjust import EffortAdjust
from grasping_simulation.experimental_scenarios import load_scenarios
import numpy as np
from numpy.typing import NDArray
import rclpy
from rclpy.utilities import try_shutdown

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'controller_stop'))
sys.path.insert(0, str(HERE.parent / 'ros_retention'))
import headless  # noqa: E402  (benchmarks/ros_retention/headless.py)
import stop  # noqa: E402  (benchmarks/controller_stop/stop.py)

CASES = (
    'hold_regoal_down',
    'hold_regoal_up',
    'hold_clamp_down',
    'hold_clamp_up',
    'contact_regoal_up',
    'free_regoal_speed',
)
JOINT_SHARE = 0.5  # published force = actuator force x tendon coefficient
WINDOW_AFTER_S = 2.0
SETTLED_FRACTION = 0.05
HOLD_BEFORE_S = 1.0  # s held by the fingers alone before the change
SPEED_FRACTION = 0.2


@dataclass(frozen=True)
class Adjustment:
    """One adjustment, measured from the simulator's actuator states."""

    gripper: str
    case: str
    repetition: int
    accepted: bool
    message: str
    answer_wall_s: float
    effort_before: float  # actuator units (N, N m)
    effort_after: float
    speed_before: float
    speed_after: float
    force_before: float  # actuator force, mean over 0.2 s before the request
    min_force: float  # smallest |actuator force| after the request
    max_force: float
    dip_ratio: float  # smallest |force| after the request / new limit
    overshoot_ratio: float  # largest |force| after the request / new limit
    settled_after_s: float | None  # sim time until |force| stays within 5 % of the limit
    opening: float  # native units, largest travel towards open after the request
    closing_travel: float  # native units, request to end of window
    measured_speed_before: float | None
    measured_speed_after: float | None
    new_speed_after_s: float | None
    object_displacement_m: float | None
    first_goal_status: str
    second_goal_status: str


def _within(values: Sequence[tuple[float, float]], target: float, fraction: float) -> float | None:
    """Return the first stamp after which every value stays within ``fraction`` of ``target``."""
    for index, (stamp, _) in enumerate(values):
        if all(abs(v - target) <= fraction * target for _, v in values[index:]):
            return stamp
    return None


def measure(
    probe: stop.Probe,
    case: str,
    repetition: int,
    request: float,
    before: tuple[float, float, float, float],
    accepted: bool,
    message: str,
    answer: float,
    efforts: tuple[float, float],
    speeds: tuple[float, float],
    closing: float,
    object_before: NDArray[np.float64] | None,
    goals: tuple[str, str],
) -> Adjustment:
    """Measure the window after ``request`` (simulation time)."""
    probe.wait_sim(request + WINDOW_AFTER_S)
    window = probe.between(request, request + WINDOW_AFTER_S)
    earlier = probe.between(request - 0.2, request)
    limit = efforts[1]
    forces = [(s[0] - request, abs(s[3]) / JOINT_SHARE) for s in window]
    travel = [closing * (s[1] - before[1]) for s in window]
    speed_before = [abs(s[2]) for s in earlier if s[0] >= request - 0.05]
    late = [abs(s[2]) for s in window if 0.1 <= s[0] - request <= 0.3]
    new_speed = None
    if case.endswith('speed'):
        target = speeds[1]
        for stamp, _, velocity, _ in window:
            if abs(abs(velocity) - target) <= SPEED_FRACTION * target:
                new_speed = stamp - request
                break
    displacement = None
    if object_before is not None:
        after = probe.evaluator.latest()
        assert after is not None
        displacement = float(np.linalg.norm(after.position - object_before))
    return Adjustment(
        gripper=probe.gripper,
        case=case,
        repetition=repetition,
        accepted=accepted,
        message=message,
        answer_wall_s=answer,
        effort_before=efforts[0],
        effort_after=efforts[1],
        speed_before=speeds[0],
        speed_after=speeds[1],
        force_before=statistics.fmean(abs(s[3]) / JOINT_SHARE for s in earlier),
        min_force=min(f for _, f in forces),
        max_force=max(f for _, f in forces),
        dip_ratio=min(f for _, f in forces) / limit,
        overshoot_ratio=max(f for _, f in forces) / limit,
        settled_after_s=None
        if case.endswith('speed')
        else _within(forces, limit, SETTLED_FRACTION),
        opening=max([0.0, *(-value for value in travel)]),
        closing_travel=travel[-1] if travel else 0.0,
        measured_speed_before=statistics.median(speed_before) if speed_before else None,
        measured_speed_after=statistics.median(late) if late else None,
        new_speed_after_s=new_speed,
        object_displacement_m=displacement,
        first_goal_status=goals[0],
        second_goal_status=goals[1],
    )


def run_case(
    probe: stop.Probe, adjuster: EffortAdjust, case: str, repetition: int, high: float
) -> Adjustment:
    """Run one case: open, place, grasp or move, adjust, measure, open."""
    scenarios = load_scenarios()
    scenario = next(
        s
        for s in scenarios.scenarios('development')
        if s.gripper == probe.gripper and s.object_name == stop.OBJECT and s.repetition == 0
    )
    trial, _ = headless.headless_trial(scenario)
    closing = 1.0 if trial.target > trial.opened else -1.0
    probe.result(probe.send(trial.opened, trial.speed, trial.effort, ready_timeout=90.0))
    probe.evaluator.reset((0.0, 0.0, scenes.GRIPPERS[probe.gripper].grasp_height))
    if case.startswith('free'):
        probe.evaluator.place_object(stop.OBJECT_AWAY)
    probe.evaluator.settle(0.5)
    new_effort = trial.effort
    if case.endswith('down'):
        new_effort = trial.effort / 2.0
    elif case.endswith('up'):
        new_effort = min(2.0 * trial.effort, high)
    new_speed = trial.speed / 2.0 if case.endswith('speed') else trial.speed
    target = stop.CLOSED[probe.gripper] if case.startswith('free') else trial.target
    first = ''
    adjuster.current = None
    if case.startswith('hold'):
        first = probe.result(probe.send(trial.target, trial.speed, trial.effort))
        probe.evaluator.remove_support()
        unsupported = probe.evaluator.latest()
        assert unsupported is not None
        probe.wait_sim(unsupported.stamp + HOLD_BEFORE_S)
        goal = None
    elif case.startswith('contact'):
        goal = probe.send(trial.target, trial.speed, trial.effort)
        moving = False
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            velocity = abs(probe.latest()[2])
            moving = moving or velocity > 0.5 * trial.speed
            if moving and velocity < 0.2 * trial.speed:
                break
            time.sleep(0.001)
    else:
        start = probe.latest()
        goal = probe.send(target, trial.speed, trial.effort)
        probe.wait_sim(start[0] + 0.4 * abs(target - start[1]) / trial.speed)
    before = probe.latest()
    held = probe.evaluator.latest()
    object_before = None if case.startswith('free') or held is None else held.position.copy()
    second = None
    sent = time.monotonic()
    if '_clamp_' in case:
        result = adjuster.adjust(new_effort)
        accepted, message = result.ok, result.message
        answer = result.answered_wall_s - result.requested_wall_s
    else:
        second = probe.send(target, new_speed, new_effort)
        accepted, message, answer = True, '', time.monotonic() - sent
    statuses = (first, '')
    measured = measure(
        probe,
        case,
        repetition,
        before[0],
        before,
        accepted,
        message,
        answer,
        (trial.effort, new_effort),
        (trial.speed, new_speed),
        closing,
        object_before,
        statuses,
    )
    if goal is not None:
        statuses = (probe.result(goal, timeout=10.0), statuses[1])
    if second is not None:
        statuses = (statuses[0], probe.result(second, timeout=10.0))
    if case.startswith('hold'):
        probe.evaluator.restore_support()
    probe.result(probe.send(trial.opened, trial.speed, trial.effort, ready_timeout=30.0))
    return Adjustment(
        **{**asdict(measured), 'first_goal_status': statuses[0], 'second_goal_status': statuses[1]}
    )


def main(argv: Sequence[str] | None = None) -> int:
    """Run every case for each gripper; write adjust.jsonl."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repetitions', type=int, default=3)
    parser.add_argument('--gripper', action='append', choices=stop.GRIPPERS, default=[])
    parser.add_argument('--case', action='append', choices=CASES, default=[])
    args = parser.parse_args(argv)
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        print('set ROS_DOMAIN_ID to a domain of its own', file=sys.stderr)
        return 1
    args.output.mkdir(parents=True, exist_ok=True)
    limits = load_limits()
    measurements: list[Adjustment] = []
    rclpy.init()
    try:
        for gripper in args.gripper or stop.GRIPPERS:
            effort = limits[gripper].effort
            assert effort is not None
            with stop.simulation(gripper, args.output / 'launch.log'):
                probe = stop.Probe(gripper)
                adjuster = EffortAdjust(
                    probe.node, probe.joint, effort.low, effort.high, spin=False
                )
                try:
                    probe.evaluator.wait_ready(90.0)
                    for case in args.case or CASES:
                        for repetition in range(args.repetitions):
                            measured = run_case(probe, adjuster, case, repetition, effort.high)
                            measurements.append(measured)
                            print(json.dumps(asdict(measured)), flush=True)
                finally:
                    probe.close()
    finally:
        try_shutdown()
    with (args.output / 'adjust.jsonl').open('w', encoding='utf-8') as stream:
        for measured in measurements:
            stream.write(json.dumps(asdict(measured)) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())

# Gripper control hardening: results

Engineering assignment 02 ("Simulation hardening and gripper control"),
branch `engineering/gripper-control-hardening`, based on `main` at
`44da6bb`. This page records what was built and what was measured. The
design documents linked below hold the details. All numbers come from the
simulation. **None is a claim about the real Franka hand or Robotiq 2F-85.**

## Completed work

| WP | Commit | SHA | Status |
|---|---|---|---|
| A | 01 feat(control): validate gripper command inputs | `0c030b5` | done |
| A | 02 feat(control): enforce gripper-specific command limits | `217dbad` | done |
| A | 03 fix(control): prevent invalid actuator commands | `8a4f142` | done |
| A | 04 test(control): cover invalid and boundary commands | `16c9507` | done |
| B | 05 feat(control): validate controller readiness | `1e8f787` | done |
| B | 06 feat(control): enforce command execution deadlines | `10badb2` | done (CI failed; fixed in `0f5291f`, `bb7ec51`, `420f7d7`) |
| B | 07 test(control): validate cancellation and timeout recovery | `5fec5c0` | done |
| C | 08 docs(simulation): establish configurable speed control design | `1bc1bd3` | done |
| C | 09 feat(franka): implement configurable gripper speed | `7804ae9` | done |
| C | 10 feat(robotiq): implement configurable gripper speed | `45d9b75` | done |
| C | 11 test(simulation): validate configurable speed response | `e2d714f` | done |
| D | 12 docs(simulation): establish configurable effort control design | `aa5a53c` | done |
| D | 13 feat(franka): implement configurable effort limits | `4631b9b` | done (CI failed; fixed in `f594694`, `420f7d7`) |
| D | 14 feat(robotiq): implement configurable effort limits | `8da95c1` | done (CI did not start, see CI results) |
| D | 15 test(simulation): validate configurable effort response | `10ec6e0` | done |
| E | 16 feat(benchmarks): add gripper parameter response experiments | `38838fe` | done |
| E | 17 test(franka): benchmark gripper parameter response | `80a8ef5` | done |
| E | 18 test(robotiq): benchmark gripper parameter response | `6199ca0` | done |
| F | 19 refactor(simulation): strengthen evaluator data separation | `0ffbb66` | done |
| F | 20 test: extend gripper control integration coverage | `4a8c005` | done |
| F | 21 ci: validate hardened gripper control | `9071000` | done |
| G | 22 build: ensure reproducible simulation environment | `e511265` | done |
| G | 23 docs: record gripper control hardening results | `ebf8773` | done (CI failed; fixed in `4c9a98b`) |

Additional commits (all fixes found by running the tests, mostly in CI, plus
one feature for the demo videos):

| SHA | Commit | Why |
|---|---|---|
| `0f5291f` | fix(control): start execution deadline at controller acceptance | on the CI runner, a short deadline expired before the controller had accepted the goal |
| `bb7ec51` | fix(control): tolerate scheduling delays in readiness checks | readiness timeouts too tight for the CI runner |
| `9180bf8` | fix(simulation): register headless speed response test | commit 11's headless test was not registered with CMake, so colcon did not run it |
| `f594694` | test: harden launch tests against discovery and timing jitter | lost first service request, float boundary, late cancellation (servo) |
| `420f7d7` | fix(control): never report success after an execution deadline | under load, a result arriving after the deadline was reported as `succeeded` |
| `37075e1` | test(simulation): drain stepped clock messages before reading the time | lifecycle test read a stale `/clock` |
| `29b293a` | feat(simulation): render speed and effort demos | the demo videos below; not in the plan |
| `4c9a98b` | test(control): check guarantees, not host timing, in deadline and speed tests | two failures of the repeated launch-test job on `ebf8773` (see CI results) |
| this commit | docs: record the CI findings after commit 23 | updates this page |

No planned commit was skipped or combined.

## Dependency changes

No installed version changed. Recorded in `dependencies.yaml`, checked by
`tests/test_dependency_smoke.py`:

| Package | Version | Commit | Why |
|---|---|---|---|
| `ros-jazzy-joint-trajectory-controller` | 4.43.1 | 09 | runs the reference ramp of the `force_pid` actuation; same ros2_controllers release as the other controllers. Added to the setup script |
| `ros-jazzy-control-toolbox` | 4.11.1 | 22 | the PID behind `force_pid`; its output clamp is the effort limit. Already installed as a dependency; now pinned and installed explicitly |
| `ros-jazzy-control-msgs` | 5.11.0 | 22 | defines `ParallelGripperCommand`. As above |

`ros-jazzy-domain-bridge` was examined for evaluator separation and **not**
installed. The project's cloud environment now runs
`scripts/setup_dev_environment.sh` instead of its own stale copy of the steps
(`docs/tutorials/development-environment.md`).

Simulation models: force-actuated variants of both grippers
(`*_force_ros2_control.xml`, `ros2_control_force_scene.xml`) were derived
next to the unchanged servo variants. The vendored upstream models and their
checksums were not modified.

## Supported commands

Clients send `control_msgs/action/ParallelGripperCommand` to
`/gripper/command` (the gripper command gateway, `grasping_control`), in the
gripper's native joint units. Ranges are from `config/grippers.yaml`.
Bounds are inclusive.

| | Franka hand | Robotiq 2F-85 |
|---|---|---|
| Joint | `finger_joint1`, opening of one finger | `left_driver_joint`, driver angle, 0 = open |
| Position | 0–0.04 m | 0–0.8 rad |
| Speed (`velocity[0]`) | 0.005–0.1 m/s, default 0.05 | 0.1–1.5 rad/s, default 1.0 |
| Effort (`effort[0]`) | 2–100 N tendon force, default 20 | 0.5–5 N·m tendon torque, default 5 |
| Goal tolerance / stall | 2 mm / < 1 mm/s for 1 s | 0.01 rad / < 0.05 rad/s for 1 s |

Default actuation is `force_pid` for both grippers (trajectory backend: speed
and effort supported). `actuation:=servo` (parallel_gripper backend) is
still supported; there, speed and effort are rejected as unsupported.
Readiness: `/gripper/ready` (`std_srvs/Trigger`). Diagnostics:
`/gripper/command_rejections` and `/gripper/command_outcomes` (JSON).
These are internal, replaceable interfaces, not the final application
messages.

## Command validation behaviour

Every goal is validated before anything reaches the controller
(`control-hardening.md`):

- structure: exactly one position, at most one velocity and one effort, an
  empty name or the actuated joint's name;
- numbers: NaN and ±inf are rejected;
- support: speed or effort on a gripper or backend without that input is
  `unsupported`;
- limits: outside the range is `out_of_range`, never clipped; zero or
  negative speed and effort are rejected;
- readiness: action server, controller loaded and active, fresh joint
  states. Otherwise the goal is rejected with the reason.

A rejected goal is refused at the request, its reason is published, and the
joint does not move. `test_command_rejection_ros.py` checks this for every
case on all three configurations. It watches the joint for 1 s and requires
less than 1e-4 m of motion (Franka) or 1e-3 rad (Robotiq).

## Timeout and cancellation behaviour

- Bounded waits: `acceptance_timeout` 2 s, `execution_timeout` 10 s
  (counted from the controller's acceptance), `cancel_timeout` 2 s. A goal
  therefore always ends within the sum of the three. (Assignment 03C: the
  execution deadline is now counted from the forwarded request; see
  control-hardening.md.)
- A completion observed after its deadline is a `timeout`, never a success.
- One outcome per accepted goal: `succeeded`, `canceled`, `preempted`,
  `timeout` or `execution_failed`.
- Cancelling holds the joint at its measured position. On an object that
  relaxes the grasp (see Known limitations). (Assignment 03C: not reliably;
  the squeeze left depends on when the hold takes effect, see
  effort-control-design.md.)
- Measured: a client cancel during a closing stroke ends the goal as
  `canceled` within about 0.15–0.18 s, with the joint stopped mid-stroke.
  Five consecutive 0.05 s deadlines all end as `timeout`, and the gateway
  recovers each time. When the controller is deactivated mid-goal, the goal
  ends as `execution_failed` within 0.07–0.14 s (`force_pid`), or as
  `timeout` at the deadline (`servo`, whose controller never ends its goal).

## Speed-response measurements

From the headless replica of the position loop (deterministic) and through
ROS 2 (one run on the development container). Times run to 90 % of the
stroke. Details in `speed-control-design.md`:

| Gripper | Speed | Headless close (s) | ROS 2 close (s) | Ideal (s) | Tracking error (headless) |
|---|---|---|---|---|---|
| Franka hand | 0.01 m/s | 3.60 | — | 3.60 | 0.2 mm |
| Franka hand | 0.02 m/s | — | 1.746 | 1.800 | — |
| Franka hand | 0.05 m/s | 0.72 | 0.680 | 0.720 | 1.0 mm |
| Franka hand | 0.1 m/s | 0.37 | 0.340 | 0.360 | 2.1 mm |
| Robotiq 2F-85 | 0.2 rad/s | 3.37 | 3.320 | 3.375 | 0.002 rad |
| Robotiq 2F-85 | 0.8 rad/s | — | 0.810 | 0.844 | — |
| Robotiq 2F-85 | 1.0 rad/s | 0.67 | — | 0.68 | 0.007 rad |
| Robotiq 2F-85 | 1.5 rad/s | 0.45 | 0.430 | 0.450 | 0.010 rad |

ROS 2 times start at motion onset (1 % of the stroke), so they are slightly
below the ideal. At every speed the fingers stop at the same place on
`cylinder_d50`. The parameter-response benchmark adds the coupling with
effort. The Franka's free-motion time does not depend on effort (5–60 N).
The Robotiq at 0.5 N·m cannot follow fast ramps: closing takes 2.06 s at
1.0 rad/s and 1.83 s at 1.5 rad/s, against 0.71 and 0.48 s at 5 N·m. A
partial target (Franka 0.03 m, Robotiq 0.2 rad) is reached in all 18
free-motion combinations of speed and effort.

## Effort-response measurements

Closing on `cylinder_d50` at the default speed (`effort-control-design.md`).
Actuator force from `/evaluator/mujoco_actuators_states` (ROS 2) and MuJoCo
(headless). Contact forces are headless ground truth:

| Gripper | Effort | Actuator force, ROS 2 | Normal force per pad, headless | Joint position |
|---|---|---|---|---|
| Franka hand | 5 N | 5.001 N | 2.5 / 2.5 N | 24.8 mm |
| Franka hand | 20 N | 20.001 N | 10.2 / 10.0 N | 24.5 mm |
| Franka hand | 60 N | 59.999 N | 30.1 / 29.8 N | 24.2 mm |
| Robotiq 2F-85 | 0.5 N·m | 0.500 N·m | 3.2 / 3.2 N | 0.331 rad |
| Robotiq 2F-85 | 2.5 N·m | 2.500 N·m | 15.2 / 15.2 N | 0.339 rad |
| Robotiq 2F-85 | 5 N·m | 4.993 N·m | 29.9 / 29.9 N | 0.350 rad |

The actuator force stays within 2 % of the limit and never exceeds it by
more than 0.1 %. Each Franka pad presses with about effort / 2. On the
Robotiq the total contact force (pads and spring links) is about 20 N per
N·m: 15.9, 55.7 and 101.5 N on the cylinder, and 12.9, 47.9 and 92.0 N on
`cube_40` (benchmark, at commit `29b293a`). Raising the Franka PID integral
gain from 1000 to 3000 brought full effort within the 1 s stall timeout
(70 N 95 % reached after 0.49 s instead of 1.98 s).

## Object retention results

The object's pedestal is removed and a 5 N downward load is applied. The
table gives the object's fall over 1 s (headless, `test_effort_response.py`)
or over 1.5 s (demo runs):

| Gripper | Effort | Drop (test) | Drop (demo) |
|---|---|---|---|
| Franka hand | 5 N | 117.5 mm (fell) | 117.5 mm (fell) |
| Franka hand | 20 N | 0.3 mm | 0.4 mm |
| Franka hand | 60 N | 0.2 mm | 0.2 mm |
| Robotiq 2F-85 | 0.5 N·m | 52.9 mm (fell) | 128.2 mm (fell) |
| Robotiq 2F-85 | 2.5 N·m | 1.1 mm | 1.1 mm |
| Robotiq 2F-85 | 5 N·m | 0.8 mm | 0.8 mm |

The lowest effort loses the loaded object, and the others hold it. While
the object is still on the pedestal, the grasp moves it by less than 1 mm at
every effort. Retention needs simulator access that ROS 2 does not expose,
so it is validated headless only.

## Demonstration videos

Rendered with `grasping_simulation.parameter_demo` from commit `29b293a`
(clean tree). Three runs side by side in each, left to right in increasing
order:

| Video | Shows |
|---|---|
| `franka_hand_speed.mp4` | free closing at 0.01, 0.05 and 0.1 m/s: 90 % after 3.61, 0.73 and 0.37 s |
| `robotiq_2f85_speed.mp4` | free closing at 0.2, 1.0 and 1.5 rad/s: 90 % after 3.55, 0.72 and 0.48 s |
| `franka_hand_effort.mp4` | grasp of `cylinder_d50` at 5, 20 and 60 N, then pedestal removed and loaded: the 5 N grasp drops the cylinder |
| `robotiq_2f85_effort.mp4` | the same at 0.5, 2.5 and 5 N·m: the 0.5 N·m grasp drops it |

The videos (25 fps, 960 × 240, 24–48 KB each) are **not committed**.
`videos/README.md` requires a decision on binary storage (Git LFS or
release assets) before the first recording is added, and that decision is
still open. They were delivered for review alongside this branch, and they
can be regenerated in about a minute (see Reproduction commands).

## Integration and regression test results

`scripts/check.sh --ros` on the development container at `29b293a`: ruff,
ruff format, mypy (strict) and 67 repository tests passed. colcon: **718
tests, 0 errors, 0 failures, 7 skipped**. The skips are intended
per-configuration skips, for example servo-only cases under `force_pid`.

Added in this assignment:

| Area | Tests |
|---|---|
| Validation and limits | `test_validation`, `test_limits`, `test_command_rejection_ros` (3 configurations) |
| Readiness, deadlines, cancellation | `test_readiness(_ros)`, `test_deadlines_ros`, `test_cancellation_recovery_ros` (3 configurations) |
| Speed | `test_speed_response` (headless), `test_speed_response_ros` |
| Effort | `test_effort_parameters`, `test_effort_ros`, `test_effort_response` (headless), `test_effort_response_ros` |
| Benchmarks | `test_parameter_response`, `test_franka_parameter_response`, `test_robotiq_parameter_response` (full 54-trial grids) |
| Evaluator separation | `test_observations`, `test_observation_boundary`, `test_observation_boundary_ros` |
| Integration | `test_grasp_cycle_ros`: one client session per configuration with rejection, grasp and hold, preemption, cancellation and re-opening; every goal accounted for |
| Regression | `test_regression_force_pid` against the new **v2** baseline (`regression_baseline_v2_force_pid.json`: free motion at 3 speeds, 4 objects, 3 efforts, per gripper). The **v1** baseline of the servo models is unchanged and still passes (`test_regression`) |
| Demo | `test_parameter_demo` |

## CI results

GitHub Actions (`.github/workflows/ci.yml`), fresh `ubuntu:24.04` container
installed with the setup script on every push:

- Runs for every commit from `0c030b5` to `4c9a98b` succeeded, except five:
  - `10badb2` failed: deadline before acceptance; fixed in `0f5291f`;
  - `0f5291f` failed: cancellation and recovery timing; fixed in `bb7ec51`,
    `f594694`, `420f7d7`;
  - `4631b9b` failed: a wall-clock speed check, and success reported after
    a deadline; fixed in `f594694`, `420f7d7`;
  - `8da95c1` ended with `startup_failure`: no job started, a transient
    platform problem. The next run, for `420f7d7`, succeeded;
  - `ebf8773` (commit 23, docs only) failed in both jobs. In the main job,
    a 0.05 s deadline cancelled the motion 0.27 s late, and the deadline
    test required the fingers to stop at a fixed distance from the target.
    In the repeat job, on its third pass, the Franka opening at 0.1 m/s
    averaged 16 % above the speed limit, against a 15 % bound. Fixed in
    `4c9a98b`: the deadline test now checks the guarantee (the fingers stop
    no further than the ramp could reach by the time the goal ended), and
    the speed bound is −15 % / +25 %. The finger's catch-up is real
    behaviour (+14 % in the deterministic replica) and is listed under
    Known limitations.
- From commit 21 (`9071000`), a second job runs the ten `grasping_control`
  launch tests three times in a row. It passed for `9071000` (17 min 26 s),
  `e511265` (15 min 47 s), `29b293a` (15 min 53 s) and `4c9a98b`
  (17 min 2 s), and failed once (`ebf8773`, above). The main job takes
  9–11 min. The main job also runs
  the parameter-response benchmark on the clean tree and keeps its JSON as
  the `gripper-parameter-response` artifact.
- The run for this commit is on the branch's Actions page.
- Timing-dependent launch tests can still fail on a loaded runner in ways
  not yet seen. The repeat job exists to expose them.

## Known limitations

- Simulation only. Speed, effort and contact forces are not calibrated
  against hardware. No real grasp force, motor current or Robotiq force
  register is modelled or claimed.
- Speed is a per-joint ramp rate in native units (Robotiq: driver rad/s, no
  mm/s mapping). Effort is an actuator force or torque limit, not a
  fingertip force. The Robotiq's pad force depends on the finger
  configuration.
- The speed limit bounds the reference ramp, not the finger. While
  catching up its initial lag, the finger moves faster than the limit:
  over 10–90 % of the stroke, up to +14 % (Franka opening at 0.1 m/s,
  headless) and +16 % measured in CI.
- Gateway deadlines are wall-clock timers and can fire late under load.
  The outcome is still `timeout`, but the motion continues until then
  (0.27 s late in one CI run).
- Low effort at high speed is accepted but effort-limited: the Robotiq at
  0.5 N·m lags ramps faster than about 0.2 rad/s.
- The Franka fingers lock when moved at 1 m/s headless (found in commit 09).
  Commands are limited to 0.1 m/s.
- Cancelling a goal holds the measured position, so cancelling during a
  grasp relaxes it.
- Under `force_pid`, the trajectory's target stays commanded after a
  `stalled` result, so the force keeps rising to the limit after the goal
  ends.
- Effort and PID parameters are node parameters on
  `/mujoco_ros2_control_node`, and the controllers' own actions remain
  reachable. Any ROS 2 client can bypass the gateway
  (`control-hardening.md`, Bypass paths). The project's own components do
  not (checked statically and on the running graph since assignment 03A);
  no access control is claimed.
- Evaluator separation is a convention checked by tests, not access control
  (`evaluator-separation.md`). The optional separate application domain
  (assignment 03A) carries the policy topics only; the command action and
  the readiness service stay on the simulator's domain.
- ROS 2 timing depends on host load. The launch tests use tolerances, and
  the regression baselines cover the headless path only.
- The headless replica is not the `control_toolbox` PID itself. ROS 2
  tests confirm agreement for the cases measured.
- The Robotiq does not reach 0.8 rad when closing empty: the pads meet at
  0.789 rad, so a fully closed goal without an object ends as `stalled`.

## Unresolved engineering problems

1. **Evaluator data in a separate DDS domain.** `domain_bridge` could keep
   ground truth off the application graph. This needs bridging of the
   action, service, `/clock` and policy topics. Prototyped in assignment
   03A (commit 03) for the topics, opt-in with `application_domain`; the
   command path cannot be bridged with domain_bridge's configuration and
   remains open. See
   [evaluator-separation.md](evaluator-separation.md#separate-application-domain-prototype-assignment-03a).
2. **controller_manager remapping warning.** `mujoco_ros2_control` 0.1.4
   hard-codes `/mujoco_actuators_states`, so the launch file must remap it,
   and controller_manager warns that remapping is deprecated. Fixing this
   needs an upstream topic parameter.
3. **Cancel semantics during a grasp.** Holding the measured position
   releases the squeeze. Whether cancel should hold the force instead is
   undecided.
4. **Gateway bypass.** PID clamps and controller actions are reachable
   without the gateway. Assignment 03A (commit 02) made the gateway's
   start-up parameters read-only and added tests that no project component
   uses a low-level path (`control-hardening.md`, What the project's own
   components guarantee). Access control for other ROS 2 processes (SROS2
   permissions, namespaces or a separate domain for the command path) is
   undecided.
5. **Force build-up after deactivation.** (Investigated in assignment 03A,
   [controller-deactivation.md](controller-deactivation.md): the last PID
   output stays applied while the controller is inactive.)
6. **Franka at 0.1 m/s** reaches its stop on the cylinder later in ROS 2
   (0.17–0.26 s) than the travel predicts (0.155 s). The cause was not
   investigated.
7. **Video storage.** Git LFS or release assets (`videos/README.md`).
8. ~~**The cloud environment's new setup script** has been run by hand but
   not yet by a freshly built session on that environment.~~ Resolved in
   assignment 03A: verified in a fresh session (see Engineering closure).

## Engineering closure (assignment 03A)

Engineering assignment 03A, work package A, closes this branch before the
adapter work. Its commits are on this branch after `0056e8d`:

| Task | Commit | SHA | Status |
|---|---|---|---|
| 01 | fix(control): address controller deactivation behaviour | `80292ca` | done ([controller-deactivation.md](controller-deactivation.md)) |
| 02 | refactor(control): strengthen command execution boundaries | `e2326a6` | done (CI failed on a timing margin; fixed in `89500ff`) |
| 03 | refactor(simulation): strengthen evaluator isolation | `7fdf053` | done (same CI failure; fixed in `89500ff`) |
| — | test(control): bound cancel-during-motion by the guarantee, not host timing | `89500ff` | additional, see below |
| 04 | docs: record engineering closure validation | this commit | done |

**Additional commit `89500ff`.** In the repeat job for `e2326a6` and
`7fdf053`, `test_cancel_during_motion` (Robotiq, `force_pid`) failed: the
fingers had covered 9.8 % of the stroke when the cancel took effect, against
a required 10 %. The test only needs to show that the motion had started and
then stopped; its lower bound is now the configuration's position tolerance
above the start, not a fraction of the stroke. Neither change was in
`grasping_control`'s code.

**Full suite.** `scripts/check.sh --ros` on the development container at
`89500ff` (with this page's changes): ruff, ruff format, mypy (strict) and
68 repository tests passed. colcon: **753 tests, 0 errors, 0 failures,
7 skipped** (the same intended per-configuration skips as above). The 35
added since `29b293a` cover the deactivation, execution boundary and
evaluator isolation tests and their lint checks.

**CI.** GitHub Actions runs for the assignment's commits: `80292ca`
succeeded. `e2326a6` (run 48074226544) and `7fdf053` (run 48077259941)
failed in the repeated launch-test job only, on the cancel-during-motion
margin described above; their main job passed. `89500ff` (run
48078825882) succeeded in both jobs (main 11 min 36 s, repeat 20 min 6 s).
The run for this commit is on the branch's Actions page.

**Fresh-session verification of the cloud environment.** A new cloud
session built from scratch on the environment (setup script included),
checked out on this branch: the virtual environment existed; `test_environment_smoke` passed
(35 tests); `ros-jazzy-domain-bridge` 0.5.0, `control-toolbox` 4.11.1,
`joint-trajectory-controller` 4.43.1 and `mujoco-ros2-control` 0.1.4 were
installed at the pinned versions; `colcon build` succeeded and the 56 tests
run there passed. This resolves unresolved problem 8.

**Metadata.** Every commit on the branch since `main`'s base has the human
author and no `Co-authored-by` or other attribution trailer (checked with
`git log --format='%an <%ae>%n%(trailers)'`). The attribution footer in the
description of pull request #1 could not be removed from this environment:
an edit through the GitHub API was reverted. Pull request #2 carries the
same footer. Both need a manual edit on GitHub.

**Limitations reviewed.** Updated above: the gateway bypass (item 4,
Known limitations), evaluator separation (the opt-in domain prototype,
item 1), the cloud environment (item 8), and force build-up after
deactivation (item 5). The others are unchanged.

**Branch dependency.** The content up to `0056e8d` is on `main` through
pull request #2. Tasks 01–04 (with `89500ff`) are on this branch only and
await review and approval; they are not merged into `main`. The adapter
foundation branch `engineering/gripper-adapter-foundation` (assignment 03A,
tasks 05–19) is based on this commit and must be merged after it.

## Reproduction commands

Environment (Ubuntu 24.04, as root):

```bash
sudo scripts/setup_dev_environment.sh
```

```bash
source .venv/bin/activate && source /opt/ros/jazzy/setup.bash
```

All checks and tests (builds `ros2_ws`):

```bash
scripts/check.sh --ros
```

Then, with the workspace sourced:

```bash
source ros2_ws/install/setup.bash
```

Parameter-response benchmark (about 12 s; JSON per gripper with provenance):

```bash
python benchmarks/gripper_parameter_response/run.py --require-clean --output /tmp/gripper_parameter_response
```

Demo videos (about 1 minute; needs `ffmpeg`):

```bash
MUJOCO_GL=egl python3 -m grasping_simulation.parameter_demo --output /tmp/parameter_demo
```

Regenerate the v2 regression baseline after an intended change
(`integration.md`):

```bash
python3 -m grasping_simulation.regression --actuation force_pid --mjcf ros2_ws/src/grasping_simulation/mjcf --config ros2_ws/src/grasping_simulation/config --output ros2_ws/src/grasping_simulation/test/data/regression_baseline_v2_force_pid.json
```

Gripper with the gateway, and a grasp command with speed and effort:

```bash
ros2 launch grasping_control gripper_control.launch.py system:=franka_hand object:=cylinder_d50
```

```bash
ros2 action send_goal /gripper/command control_msgs/action/ParallelGripperCommand "{command: {position: [0.0], velocity: [0.05], effort: [20.0]}}"
```

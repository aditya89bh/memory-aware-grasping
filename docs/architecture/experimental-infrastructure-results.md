# Engineering closure and experimental infrastructure: results

Engineering assignment 03C ("Engineering Closure and Experimental
Infrastructure"), branch `engineering/experimental-infrastructure`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open.

- Every number comes from the simulation: the MuJoCo models through ROS 2,
  or their headless replica. **None is a claim about the real Franka hand or
  Robotiq 2F-85, and nothing here is a physical safety guarantee.**
- No adaptive control, experience memory or retrieval was implemented. The
  frozen conventional profiles are unchanged. No new signal was exposed to
  application controllers.
- An application outcome is not an evaluator label. Evaluator labels are not
  written into application records.

## Branch dependency

This branch is based on `engineering/conventional-grasp-controller` at
`61bbf70` (assignment 03B). That branch is based on
`engineering/gripper-adapter-foundation`, the head of the open, unmerged
pull request
[aditya89bh/memory-aware-grasping#3](https://github.com/aditya89bh/memory-aware-grasping/pull/3).
Neither base is merged into `main`. This branch must be merged after them,
or together with them. Nothing was merged into `main`, and the research
branch was not touched.

## Scope

| Task | Result |
|---|---|
| A. Timing-sensitive tests | Causes found and fixed in the tests (fixed delays, overlapping deadlines, wrong time references) and in the gateway (deadline basis, stalled-executor ordering, an upstream cancellation race). No tolerance was widened. |
| B. Stop and hold | Both stay **unsupported**; exact blockers recorded. Backend hold and cancellation during loaded grasps validated, and one claim made earlier in this assignment corrected (cancelling does not reliably relax a squeeze). |
| C. Sensing | Audit of every mechanism and a feasibility report. Proposals only: nothing exposed. |
| D. Objects | Parameterised generator, 29 generated objects plus the original four, versioned development, validation and reserved evaluation splits. |
| E. Retention through ROS 2 | Evaluator tools (support removal, external loads, world reset) and a harness that runs the frozen conventional controller through the full ROS 2 and MuJoCo loop with separate application and evaluator records; agreement with the headless evaluation measured. |
| F. Validation | Regression tests, repeated launch tests, CI, reproduction of the frozen tuning, this page. |

## A. Timing-sensitive launch tests

Each intermittent failure was traced to an assumption about timing. Each
fix removes the assumption. No tolerance was widened, and no assertion was
removed except where it stated something that is not true of the system
(test B below).

| Failure (CI or local, under load) | Assumption | Fix | Commit |
|---|---|---|---|
| `test_deadlines_ros`: the deadline cancel arrived after the trajectory ended | a 0.4 s stroke outlasts a 0.05 s deadline even when the deadline is enforced late | close at 0.01 m/s (4 s stroke) with a 0.5 s deadline; require the cancellation during the ramp | `3a4445c` |
| `test_cancellation_recovery_ros`, cancel during motion: cancelled at 0 mm, or at 0.776 of 0.8 rad | a fixed 0.1 or 0.2 s delay lands mid-stroke | cancel once the joint is seen moving; minimum speed for force_pid | `dca8d1a` |
| same test: Robotiq force_pid goal ended by its 3 s execution deadline before the cancellation | the 8 s slow ramp fits in the 3 s deadline | the execution deadline exceeds the commanded ramp in that test | `13cb609` |
| `test_controller_lost_during_execution`: 2.99 s > 1 s | controller_manager answers the switch request promptly | the 1 s bound is measured from the switch's completion | `13cb609` |
| `test_recovery_after_repeated_timeouts`: a Robotiq servo goal with a 0.05 s deadline **succeeded** | the gateway observes the controller's acceptance when it happens | the gateway counts the execution deadline from the forwarded request | `f73d90d` |
| same test: Franka force_pid "cancellation not confirmed" after a 2.6 s gateway stall | the deadline timer is served after results that arrived during a stall | a confirmation observed late counts; waits expire only on the deadline check after the one that found them expired | `f73d90d` |
| `test_adapter_integration_ros::test_cancellation`: Robotiq servo goal SUCCEEDED | a fixed 0.1 s delay lands inside a 0.3 s stroke | an attempt whose cancellation the gateway refused (goal already ended) is repeated, up to 3 times; an accepted cancellation must end as canceled | `13cb609` |
| `test_hold_ros`: Robotiq servo goal **never ended** | a controller that accepts a cancellation ends the goal | the gateway ends such a goal after `cancel_timeout` as `execution_failed` ("cancellation not confirmed"); see the upstream race below | `1b0944c` |
| retention harness: readiness stayed unknown | every `/gripper/ready` request is answered | the transport resends a request unanswered for `ready_max_age_s` | `eaf5b86` |

**Upstream race (parallel_gripper_controller 4.43.1 with realtime_tools).**
When the controller's own stall or success check sets the goal's result
just before a cancellation arrives, `setCanceled` is ignored. rclcpp_action
has already moved the goal to CANCELING, and the controller will not
succeed a canceling goal, so the goal never ends. The gateway now bounds
this case. `test_unconfirmed_cancel_ros` reproduces it with a stand-in
controller: the goal ends after 2.0 s, where the old gateway waited 11.8 s.
It is not fixed upstream here; the dependency version is unchanged.

**Remaining exposure.** In one CI iteration the whole runner stalled for
seconds: the gateway enforced a 0.05 s deadline 2.68 s late, and failures
appeared in four test files at once. Two failures from that iteration have
no fix in this branch:

- `test_session_lifecycle_ros::test_c` expects the Robotiq to move 2 mm
  within a 0.4 s wall-clock deadline; it moved 0 mm. The likely cause is
  that the simulation was not advancing during the stall; this was not
  measured.
- `test_hold_ros` (Franka force_pid) is covered by the correction under B.

Gateway deadlines are wall-clock bounds by design, while the simulator
advances in simulation time. When the host cannot keep the simulation at
real time, motion per wall-clock second falls. No test that pairs a short
wall-clock deadline with an expected amount of motion can hold through an
arbitrarily long host stall. This is reported, not hidden: the CI job runs
every launch test three times.

Repeated runs after the fixes (two or four busy processes on four CPUs,
with the retention measurement also running): `test_unconfirmed_cancel_ros`
5/5, `test_hold_ros` 5/5 and 3/3, `test_cancellation_recovery_ros` 3/3,
`test_deadlines_ros` 3/3, `test_adapter_integration_ros` 3/3.

## B. Stop and hold

Both stay **unsupported** (`grasping_control.application.operations`). The
blockers:

- **Hold.** Once a grasp goal ends, the last target simply stays
  commanded: the squeeze stays at the actuator limit for 5 s, with the
  fingers still (`test_hold_ros`). That is not a hold behaviour of its own,
  and no backend observes retention, so a hold could not be verified.
- **Stop.** Neither controller can hold its own current reference. A
  gateway stop holding the reference sampled from `controller_state` was
  prototyped and rejected: under load the gateway saw the reference up to
  about 120 ms late, so the held position fell back in the opening
  direction (1.2 mm Franka, 8–12 mrad Robotiq). At first touch the
  reference is at the surface, with no squeeze commanded. A reliable stop
  has to be taken inside the real-time control loop. Deactivating the
  controller is not a stop: with force_pid the last force stays applied.
- **Cancellation during a loaded grasp** (validated). Both controllers hold
  the measured position. The fingers never opened, in any local or CI run.
  The squeeze left is **not determined by the cancellation**: force_pid
  keeps its PI integral, so what remains is whatever had built up when the
  hold took effect. CI runs left 74–110 % of the force at the cancellation
  request (Franka, force_pid), 52–131 % (Robotiq, force_pid) and 0.2–20 % of
  the limit (Robotiq, servo). The first version of `test_hold_ros`
  (`4bceac6`) and the blocker text (`aee50d7`) claimed the squeeze
  relaxes. That claim came from local runs where the cancellation took
  effect promptly, and CI disproved it. It was corrected in `a64667d`: the
  test now requires what held in every run (no opening, the reference back
  at the measured position, the squeeze within the effort limit).

## C. Sensing

`docs/simulation/sensing-audit.md` lists every mechanism in the models and
on the live ROS 2 graph. `docs/architecture/gripper-sensing-feasibility.md`
records, for each candidate signal: the hardware equivalent, the MuJoCo
mechanism, the ROS 2 path, the unit, noise and limitations, whether it is
measured, estimated or privileged, and whether the Franka hand and Robotiq
2F-85 have it. Findings:

1. Only the actuated joint position is measured, exactly, with no noise.
   Velocity and effort are NaN on `/joint_states`.
2. No model has a sensor. Force, contact and object state are simulator
   ground truth, behind the evaluator boundary.
3. The applied effort *limit* is known; the applied force is not.
4. Stall is the only object-related cue the application has.
5. `controller_state` and the controller-manager introspection topics are
   on the graph but unclassified.
6. mujoco_ros2_control 0.1.4 can add F/T, IMU and frame sensors with noise
   by configuration; touch and actuator-current sensing need a plugin.

Nothing was exposed to application controllers. The five decisions the
feasibility report asks for are listed under "Decisions required" below.

## D. Object library and splits

`grasping_simulation.object_library` expands the families declared in
`config/object_library.yaml` into named objects (the name encodes shape,
size, height, mass and friction) and writes deterministic MJCF files with a
SHA-256 manifest (`mjcf/objects/library_v1`); a test regenerates and
compares them. 29 objects in six families: cylinders, boxes, diagonal
boxes, upright capsules, spheres and one tall cylinder. Widths are 25–60 mm,
heights 40–70 mm, masses 0.05–0.3 kg and frictions 0.5–1.0. Each object
passed numerical checks in both gripper scenes (rests clear of the open
fingers for 4 s; a 2 s squeeze stays finite with under 5 mm penetration).
No grasp outcome was computed for them, so nothing was tuned on any of
them. Excluded by those checks: a 50 mm capsule (toppled) and 80 and
100 mm tall cylinders (touch the open gripper).

`config/experimental_scenarios_v1.yaml` freezes three disjoint splits
(dealt per family from seed 2026, recomputed by a test):

| Split | Objects | Use |
|---|---|---|
| development | 17 (incl. `cylinder_d30`, `cylinder_d70`) | design and tuning |
| validation | 9 (incl. `cylinder_d50`, `cube_40`) | checking choices; never tuned on |
| reserved_evaluation | 7 | the final comparison only; never run in this assignment |

The four original objects are unchanged and keep their roles from the
frozen tuning. Conditions: both grippers, three placements (nominal and two
seeded offsets of at most 2 mm), support removal, and four loads: 5 N down
(the reference), 2.5 N down, 10 N down and 2.5 N lateral. The criterion is
the existing one: at most 5 mm displacement in 1 s. Expanding the reserved
split requires `allow_reserved=True`.

## E. Retention through ROS 2

### Evaluator tools

`simulation.launch.py ... evaluator_tools:=true` (also through
`gripper_control.launch.py`) makes the pedestal a removable free body
(1 kg) and loads mujoco_ros2_control's ExternalWrenchPlugin. Its services
are remapped under `/evaluator` (`set_free_joint_state`, `apply_wrench`),
next to the existing `/evaluator/object_odometry`.
`grasping_simulation.ros_evaluation.RosEvaluator`:

- resets the world (`reset_world` with an object override; placement within
  about 0.1 mm);
- removes and restores the support;
- applies a world-frame load for a window of simulated time. The plugin
  applies its force in the body frame, although its message says world
  frame, so the force is rotated from the world frame at the start of the
  load;
- measures displacement from the last sample before the load to the end of
  the window.

The module is listed as a ground-truth module in
`test_observation_boundary.py`, so application code cannot import it.

### Harness and separation

`benchmarks/ros_retention/measure.py` runs each trial with two ROS 2 nodes
in one process, on separate executors:

- the **application** node: a gripper session over the gateway, the frozen
  `ConventionalController`, and its own `TrialRecorder`;
- the **evaluator** node: reset, support removal, load, `EvaluationRecord`.

The controller's trial is recorded before the evaluator measures anything,
and nothing flows from the evaluator to the application. The object
category the controller receives is declared from the nominal width, never
sensed. `run.json` lists every topic the application node subscribed to:
only `/clock`, `/joint_states`, `/gripper/command_outcomes` and the
`/gripper/command` action's feedback and status (readiness is a service). `test_ros_retention_harness.py` checks one retained
and one dropped scenario, the separation of the records and the topics
(3 of 3 runs passed).

### Results (development and validation, 624 trials each way)

Results: `results/ros_retention/development_validation/` (provenance in
its README). Retained trials per gripper and load, each of 78 (26 objects, three
placements):

| Gripper | Path | 2.5 N down | 5 N down (reference) | 10 N down | 2.5 N lateral |
|---|---|---|---|---|---|
| Franka hand | headless | 78 | 78 | 54 | 78 |
| Franka hand | ROS 2 | 72 | 75 | 52 | 72 |
| Robotiq 2F-85 | headless | 71 | 69 | 68 | 75 |
| Robotiq 2F-85 | ROS 2 | 70 | 70 | 66 | 67 |

The labels agree in **573 of 624** trials (91.8 %). For trials retained on
both paths, the displacement under load differs by a median of 1.6 µm
(Franka) and 6.1 µm (Robotiq); the largest difference is 0.94 mm and
3.4 mm.

The 51 disagreements:

1. **37: upright capsules at the offset placements**, both grippers,
   retained headless and not retained through ROS 2. The cause was
   reproduced headless. A capsule standing on its rounded end is statically
   unstable. On the static pedestal of the headless evaluation it stays put
   (under 0.06 mm in 2 s). On the free 1 kg support of the evaluator tools,
   whose own settling moves it about 0.16 mm, a capsule placed 0.5–1.1 mm
   off centre has moved 1.2–2.4 mm after 0.5 s and lies about 0.13 m away
   after 1 s. That is exactly what ROS 2 recorded (1.3–2.6 mm at the end of
   the 0.5 s settle, 0.13–0.21 m before the load). No capsule at the nominal
   placement disagrees. This is a property of the evaluator's support and of
   these objects, not of the ROS 2 control path. The object-library checks
   (`0679cfb`) ran with the static pedestal at the nominal placement only,
   so they did not catch it.
2. **14: Robotiq with the 25 mm cylinders and the light 40 mm f100
   cylinder at offsets.** In 12, headless drops the object under the load
   (40–495 mm) while ROS 2 holds it (under 1 mm), with the same displacement
   before the load. The cause has **not** been established. One candidate
   is that the ROS 2 path holds the grip longer before the load (settling,
   support removal) and the PI integral builds more squeeze; this was not
   verified. In the other 2, ROS 2 drops the object. In one the object was
   knocked off the pedestal before the load (0.146 m), as already seen with
   light cylinders.

**The reference criterion counts some dropped objects as retained.** It
looks only at displacement under the load. An object that fell out of the
grasp before the load lies still and does not move 5 mm. In the ROS 2 run,
7 trials are labelled `retained` although the object had already moved
0.15–0.19 m before the load (capsules, and one 25 mm cylinder). The
application's own position evidence classified 22 Franka capsule trials as
`failure` (fingers closed with nothing between them): 20 of them labelled
`not_retained` and 2 `retained` by the criterion. The labels are reported as
the criterion gives them, because the brief makes it the reference. A
criterion version 2 that also bounds the displacement before the load needs
approval (see decisions).

**Application outcomes.** The application reported `unknown` for 602
trials and `failure` for 22. It never reported success: no admissible
evidence of an object exists (section C). The cross-tabulation above was
made offline for this page. No label was written to an application record.

## F. Validation

| Check | Result |
|---|---|
| `scripts/check.sh --ros` at `24c0180` (lint, mypy, repository pytest, colcon build and test of both packages) | repository tests 70 passed; colcon 1682 tests, 0 errors, 1 failure, 7 skipped. The failure, `test_evaluator_tools` test 4 (Robotiq: the object sagged 0.525 mm against a 0.5 mm bound), was fixed in `8d3bcf7`; that target then passed 3 of 3 |
| `grasping_control` unit tests (no ROS) | 584 passed |
| Reproduction of the frozen conventional tuning (`tune.py` for both splits, then `compare.py`) after `run_trial` gained its optional load | all four committed result files reproduced |
| Repeated launch tests under load (section A) | all passed |
| `test_ros_retention_harness` | 3 of 3 |

The 7 skips are the parametrized launch-test cases already listed in
`docs/tutorials/development-environment.md`.

**CI** (two jobs per push: full checks in a fresh `ubuntu:24.04` container,
including the tuning reproduction; every `_ros` launch test three times):

| Commit | Result | Cause of failure |
|---|---|---|
| `aee50d7` | failed (repeated launch tests) | one iteration with a multi-second stall of the runner; addressed in `1b0944c`, `f73d90d`, `13cb609` and `a64667d` (section A) |
| `4d2f297` | passed | |
| `8f582b8` | failed | `test_hold_ros`: a Robotiq servo goal never ended (upstream race); fixed in `1b0944c` |
| `a7dca4f`, `eaf5b86`, `44861b8` | failed | `test_hold_ros` "relaxes" assertions; the claim was wrong, corrected in `a64667d`. At `a7dca4f` also a Franka goal with a 0.05 s deadline ended as "deadline expired before the joint settled": the gateway had observed the acceptance late, fixed in `f73d90d` |
| `1b0944c` | passed | |
| `13cb609` | failed (full checks) | `test_evaluator_tools` sag; fixed in `8d3bcf7` |
| `a0e99f4` | failed (repeated launch tests) | `test_hold_ros` "relaxes" (131 %); corrected in `a64667d` |
| `a64667d` | passed | |

The status of the final commits is in the final report of this assignment.

## Commits

Planned tasks:

| Task | Commits |
|---|---|
| A | `3a4445c`, `dca8d1a`, `13cb609` |
| B | `4bceac6`, `aee50d7` |
| C | `4553b68`, `4d2f297` |
| D | `ffbd3f5`, `0679cfb`, `8f582b8` |
| E | `a7dca4f`, `44861b8`, `a0e99f4`, `24c0180` |
| F | this page |

Additional commits, each a defect found while doing the planned work:

- `eaf5b86`: the application transport waited forever for a lost
  readiness request (found by the retention harness).
- `1b0944c`: the gateway waited forever for a goal whose cancellation the
  controller had accepted but never ended (upstream race, found in CI).
- `f73d90d`: two gateway timing assumptions that fail when the gateway
  process stalls (found in CI).
- `a64667d`, `35301be`: correction of this assignment's own claim that
  cancelling a loaded grasp relaxes the squeeze, and of the reported range.
- `8d3bcf7`: the evaluator-tools test confused the grip's sag with a push
  by the support.

No commit was skipped or combined across tasks. No commit carries an
attribution trailer, and all use the existing author identity. Note on the
working environment: early repeated "under load" runs of this assignment
left orphaned CPU-load processes behind (load average 49 on 4 CPUs) until
the helper script was fixed. Results quoted from runs "under N busy
processes" before that fix may have run under more load than stated, never
less.

## Decisions required

Nothing below was decided in this branch.

1. **Sensing for the adaptive and memory architectures**: which signals
   may be used, given that only position, velocity (estimated) and an
   object-detection status exist on both stock grippers; whether add-on
   sensing (wrist F/T, fingertip contact) is in scope; the source of every
   noise and delay parameter; the classification of `controller_state` and
   the controller-manager topics; whether effort/current is modelled
   (`gripper-sensing-feasibility.md`).
2. **Retention criterion version 2**: bound the displacement before the
   load as well, so that an object dropped before the load is not counted
   as retained (7 such labels in the ROS 2 run).
3. **Scenario set v2**: the upright capsules are statically unstable on a
   free support. Either remove them, or change the evaluator's support so
   that it does not move before removal (a fixed support that is
   teleported away). v1 is frozen and was not changed.
4. **Stop and hold**: a reliable stop needs a controller that holds its own
   reference inside the real-time loop. A hold needs evidence of retention,
   which depends on decision 1.
5. **Upstream race**: report it to ros2_controllers, or pin a version that
   fixes it. The gateway's bound stays either way.
6. **Unexplained Robotiq difference**: the ROS 2 path holds 25 mm cylinders
   that the headless path drops (12 trials). It should be explained before
   headless results stand in for ROS 2 results on small objects.

## Reproduction commands

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    scripts/check.sh --ros
    ROS_DOMAIN_ID=77 python benchmarks/ros_retention/measure.py \
        --split development --split validation --output <dir>
    python benchmarks/ros_retention/headless.py \
        --split development --split validation --output <dir>
    python benchmarks/ros_retention/agreement.py <dir>
    python benchmarks/conventional_baseline_tuning/tune.py --split development --output <dir>
    python benchmarks/conventional_baseline_tuning/tune.py --split held_out --output <dir>
    python benchmarks/conventional_baseline_tuning/compare.py <dir>

The reserved evaluation split must not be run until the final comparison.

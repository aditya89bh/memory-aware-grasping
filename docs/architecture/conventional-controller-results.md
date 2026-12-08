# Common gripper interface and conventional controller: results

Engineering assignment 03B ("Common Gripper Interface and Conventional
Controller"), branch `engineering/conventional-grasp-controller`, implementing
`docs/architecture/0004-gripper-application-and-conventional-control.md` of
the research branch `research/p02-a` at `375fd7a`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open.

- Every number comes from the simulation: the MuJoCo force_pid models through
  ROS 2, or their headless replica. **None is a claim about the real Franka
  hand or Robotiq 2F-85.**
- A completed command is not a successful grasp.
- An application outcome is not an evaluator label.

## Branch dependency

This branch is based on `engineering/gripper-adapter-foundation` at
`6fc176f`. That branch is the head of pull request
[aditya89bh/memory-aware-grasping#3](https://github.com/aditya89bh/memory-aware-grasping/pull/3),
which is open and unmerged; its merge into `main` awaits approval. This
branch must be merged after it, or together with it. Merged alone, it would
bring PR #3's commits along.

## Scope

Built:

- typed application records;
- the common gripper protocol;
- application capabilities;
- a gripper session with command resolution, bounded asynchronous commands,
  a state machine, cancellation and explicit recovery;
- Franka and Robotiq application integration;
- outcome evidence and an evidence-based classifier;
- the conventional baseline: fixed versioned profiles, deterministic
  selection, execution, failure handling and diagnostic records;
- offline tuning on development objects with a held-out report;
- a ROS 2 node and launch file;
- end-to-end tests, CI and a demo.

Not built, as required:

- adaptive control, memory, retrieval or transfer;
- effort escalation, or retries after a physical failure;
- automatic release, recovery or hold;
- new sensors;
- custom messages;
- access control: the boundary documents paths and does not enforce them;
- hardware claims.

The research branch was not modified.

## Commits

### Planned tasks

| # | SHA | Message |
|---|---|---|
| 01 | `989984e` | feat(application): establish typed grasp data structures |
| 02 | `5ec907c` | feat(application): define common gripper protocol |
| 03 | `970449a` | feat(capabilities): expose application operation support |
| 04 | `144a858` | feat(application): establish gripper execution session |
| 05 | `c23a041` | feat(application): resolve and validate grasp commands |
| 06 | `6246dbd` | feat(franka): integrate common application interface |
| 07 | `52c73fe` | feat(robotiq): integrate common application interface |
| 08 | `3b412fb` | test(application): validate interchangeable gripper adapters |
| 09 | `6c99078` | feat(outcomes): classify command execution results |
| 10 | `3706add` | feat(outcomes): establish grasp evidence model |
| 11 | `3df9150` | feat(outcomes): implement evidence-based grasp classification |
| 12 | `fd63ccb` | test(outcomes): validate classification and evidence isolation |
| 13 | `9f743e4` | feat(execution): implement gripper session state machine |
| 14 | `5b8d930` | feat(execution): implement bounded asynchronous commands |
| 15 | `faa73fc` | feat(execution): implement cancellation and recovery handling |
| 16 | `907e1ac` | feat(execution): define hold stop and release operations |
| 17 | `7d8f72a` | test(execution): validate lifecycle and recovery semantics |
| 18 | `8114087` | feat(conventional): establish baseline parameter profiles |
| 19 | `e7b9d79` | feat(conventional): implement deterministic profile selection |
| 20 | `e4851d9` | feat(conventional): implement baseline grasp execution |
| 21 | `e60fde3` | feat(conventional): implement deterministic failure handling |
| 22 | `460a640` | feat(records): record conventional grasp executions |
| 23 | `870eb95` | feat(benchmarks): establish conventional baseline tuning |
| 24 | `b12571a` | test(franka): tune conventional grasp parameters |
| 25 | `0790f02` | test(robotiq): tune conventional grasp parameters |
| 26 | `cc51205` | feat(ros2): integrate conventional grasping application |
| 27 | `abafd81` | test(integration): validate conventional multi-gripper execution |
| 28 | `49d8ae6` | ci: validate conventional grasping architecture |
| 29 | `4f46b62` | feat(demo): demonstrate conventional multi-gripper control |
| 30 | this commit | docs: record conventional controller implementation results |

### Additional commits

Each was found necessary while doing the planned work and is committed
separately.

| SHA | Message | Why |
|---|---|---|
| `cc60d8f` | feat(execution): verify motion before resolving interrupted commands | A cancelled or timed-out command used to be judged at its terminal response, while the fingers were still moving. It now resolves only once the fingers are verified stationary (settling phase), and otherwise requires recovery. |
| `43f516f` | feat(execution): refuse commands without current observations | Without a current aperture reading, motion can never be verified, so the session now refuses to command. |
| `a32b2f5` | fix(robotiq): read the open stop within a small tolerance | At the open stop the driver rests at −0.1 to −1.6 mrad. These readings were reported invalid and are now read as the open stop within 5 mrad, marked as an estimate. |
| `1ef8856` | fix(adapters): tolerate the simulation clock lagging joint states | `/clock` lags joint-state stamps by about 2 ms, which made readings "stamped ahead" and therefore invalid. The tolerance is now 10 ms. |
| `6376a5f` | test(benchmarks): report the frozen baseline on held-out objects | The held-out run must use the frozen, committed profile file on a clean tree, so it could not be part of commit 25. |
| `f34ea53` | test(application): answer a stall as the trajectory backend does | The live ROS 2 run showed that the gateway reports a settled stall as SUCCEEDED with `stalled`. The test double answered ABORTED; it now matches the gateway. |
| `d7b73ff` | test(execution): keep the unresolved command moving during recovery checks | A CI timing failure of `test_session_lifecycle_ros`; see [Tests and CI](#tests-and-ci). |

### Deviations

- **Commit 12** also adds `grasping_simulation/evaluation.py` and its test.
  This is the evaluator-side record and retention module (retention
  criterion, evaluator labels, offline join by trial id). Validating
  evidence isolation needed an evaluator side to isolate from, and the plan
  had no separate task for it.
- No planned task was skipped or combined.
- The conventional tuning runner is `tune.py`, not `run.py`. mypy refuses
  two top-level modules named `run`.

## Architecture

Application side (`grasping_control.application`). It never imports
simulator ground truth; `test_observation_boundary` checks this.

```text
TaskContext (declared inputs only)
   │
ConventionalController ── ProfileSet (config/conventional_profiles.yaml, frozen 0.3.0)
   │  select_profile → validate every command → open → grasp → observe window
   │  → classify (evidence) → record → release only if the task asks
   │
GripperSession (GripperProtocol) ── SessionStateMachine, CommandBudget/Deadlines,
   │                                 MotionMonitor, CapabilityResolver
   │
adapter (Franka / Robotiq: aperture ⇄ native joint units)
   │
GatewayTransport (/gripper/command action, /gripper/ready, /gripper/command_outcomes)
JointStateSource (/joint_states, node clock)
```

The evaluator side is `grasping_simulation.evaluation` and
`grasping_simulation.conventional_tuning`. It works from simulator ground
truth, offline only, and is joined to application records by trial id
only.

## Supported operations

| Operation | Support | Notes |
|---|---|---|
| open, move, grasp, release | supported (trajectory backend; both grippers) | resolved to native units; out-of-range values are refused, never clipped |
| get_observations, get_capabilities | supported | readings are measured, estimated, stale, missing, invalid or unavailable; never zero-filled |
| cancel | supported for the active goal | resolution waits for verified stationary fingers; otherwise recovery is required |
| recover | explicit only | needs readiness and verified stationary fingers; never releases |

## Unsupported operations and limitations

- **hold, stop: unsupported.**
  - There is no stop interface.
  - Cancelling ends only the active goal.
  - Controller deactivation is not a stop.
  - After a grasp, the last target stays commanded. That is not a verified
    hold.
  - Blockers are recorded in `application.operations`.
- **parallel_gripper backend.** The baseline has no profiles for it (the
  servo model), so the node and selection refuse it.
- **Outcomes.**
  - With an object between the fingers, the application has no evidence
    about the object (no force or tactile sensing), so the outcome is
    UNKNOWN.
  - FAILURE is reached only where the evidence decides it: the Franka's
    measured aperture closing on nothing.
  - The Robotiq aperture is a calibrated estimate, so the Robotiq never
    reaches FAILURE.
  - SUCCESS is never established in this simulation setup.
- **One command at a time per gripper.** There is no implicit preemption.
  After a grasp only an explicit release is accepted, so several trials need
  `release_after`.
- **Speed limits.** The tuned speeds are at each gripper's configured limit:
  Franka 0.1 m/s and Robotiq 1.5 rad/s.
- **Tuning scope.** Tuning uses the headless replica of the trajectory
  backend, two development objects, default MuJoCo friction and one load
  direction.
- **Exit status.** `ros2 launch` itself returns 0; the node's exit status
  is in its log.

## Configuration

`config/conventional_profiles.yaml`: schema `conventional-grasp-profiles/1`,
version 0.3.0, status `frozen`. It has 8 profiles, all on the trajectory
backend. Retries are physical 0 and transient 1, and the recovery action
is `report_unresolved`. Every profile has a command deadline of 5 s and an
observation window of 1 s.

| Gripper | Category (declared) | Open aperture | Close target | Speed | Effort |
|---|---|---|---|---|---|
| franka_hand | small / medium / large / default | 0.06 / 0.08 / 0.08 / 0.08 m | 0 m | 0.1 m/s (finger) | 20 N (tendon force limit) |
| robotiq_2f85 | small / medium / large / default | 0.06 / 0.08 / 0.085 / 0.085 m | 0 m | 1.5 rad/s (driver) | 2.5 N·m (driver torque limit) |

The categories are declared widths: small up to 40 mm, medium up to 60 mm,
large up to 75 mm. Default is undeclared and uses the fallback.

The node is `ros2 launch grasping_control conventional_grasp.launch.py
system:=<gripper>`, with these parameters:

- the declared category, trials, `release_after`, record and profile files;
- the namespace;
- the gateway and joint-state names.

## Tuning (development objects only)

`benchmarks/conventional_baseline_tuning` (headless). The split was fixed
before any run.

| Split | Objects |
|---|---|
| development | `cylinder_d30`, `cylinder_d70` |
| held-out | `cylinder_d50`, `cube_40` |

Each combination ran three placements per object (nominal, then ±2 mm
seeded offsets): 72 trials per gripper. Retention uses the evaluator's
fixed criterion: the support is removed, a 5 N downward load is applied for
1 s, and the object counts as retained if it moves at most 5 mm.

The selection rule was fixed before any run:

1. highest development retention rate;
2. then a one-step effort margin;
3. then the lowest effort;
4. then the shortest mean closing duration;
5. then the lowest speed.

**Franka hand** (from 0.05 m/s and 20 N): `results/conventional_baseline_tuning/franka_hand_development.json`, clean tree at `870eb95`.

| Effort | 0.02 m/s | 0.05 m/s | 0.1 m/s |
|---|---|---|---|
| 5 N | 0/6 retained | 0/6 | 0/6 |
| 10 N | 6/6 | 6/6 | 6/6 |
| 20 N | 6/6 (0.66 s) | 6/6 (0.27 s) | **6/6 (0.12 s), selected** |
| 40 N | 6/6 | 6/6 | 6/6 |

- At 5 N the object drops about 0.12 m under the load.
- At 10 N and above it moves at most 0.7 mm.
- The actuator sits at the effort limit once it is on the object.
- All labels are repeatable.
- Result: 0.1 m/s and 20 N. 10 N retains too, but has no margin because
  5 N fails.

**Robotiq 2F-85** (from 1 rad/s and 5 N·m): `results/conventional_baseline_tuning/robotiq_2f85_development.json`, clean tree at `b12571a`.

| Torque | 0.5 rad/s | 1.0 rad/s | 1.5 rad/s |
|---|---|---|---|
| 0.5 N·m | 3/6 retained | 3/6 | 1/6 (not repeatable) |
| 1.0 N·m | 6/6 | 6/6 | 6/6 |
| 2.5 N·m | 6/6 (0.44 s) | 6/6 (0.22 s) | **6/6 (0.20 s), selected** |
| 5.0 N·m | 6/6 | 6/6 | 6/6 |

Linkage behaviour:

- The driver stops near 0.53 rad on the 30 mm cylinder and near 0.14 rad on
  the 70 mm one.
- The weakest torque fails only on the wide object.
- At 2.5 N·m the pad contact force is about 59 N on the wide object and
  47 N on the narrow one.
- Torques (N·m) are reported beside forces (N), never converted, and never
  compared with the Franka's N.

Result: 1.5 rad/s and 2.5 N·m. 1.0 N·m retains too, but has no margin.

The profile file was frozen at 0.3.0 before any held-out trial.

## Independent retention on held-out objects

Measured by the evaluator, not the application. The frozen profiles were
run once on a clean tree at `0790f02`, three placements each, with no grid:

| Gripper | Object (declared) | Retained | Max displacement under load | Mean closing duration |
|---|---|---|---|---|
| franka_hand | `cylinder_d50` (medium) | 3/3 | 0.4 mm | 0.16 s |
| franka_hand | `cube_40` (small) | 3/3 | 0.3 mm | 0.10 s |
| robotiq_2f85 | `cylinder_d50` (medium) | 3/3 | 0.8 mm | 0.28 s |
| robotiq_2f85 | `cube_40` (small) | 3/3 | 0.1 mm | 0.19 s |

These results are **preliminary**: two held-out objects, a headless replica,
in simulation. A test ties the held-out results to the current profile
file's SHA-256, so they must be rerun when the file changes.

## Tests and CI

| Suite | Result |
|---|---|
| `grasping_control` unit tests (no ROS) | 576 passed |
| Repository tests (`tests/`) | 70 passed |
| `scripts/check.sh --ros` (lint, mypy, pytest, colcon build and test of both packages) | 1423 tests, 0 errors, 0 failures, 7 skipped |
| `test_conventional_grasping_ros` (node end to end, both grippers) | 3 of 3 consecutive runs passed, about 17 s each |
| `test_session_lifecycle_ros` | 3 of 3 consecutive runs passed after `d7b73ff` |
| `compare.py` on a fresh tuning run | all 4 committed result files reproduced |

The 7 skips are parametrized launch-test cases that do not apply to one
launch configuration. They are listed in
`docs/tutorials/development-environment.md`.

CI runs two jobs on every push.

1. **Full checks** in a fresh `ubuntu:24.04` container. Since `49d8ae6`
   this job also reproduces the conventional tuning and compares it with the
   committed results.
2. **Repeated launch tests:** every `_ros` test three times.

On this branch, two runs failed:

- **`0790f02`, repeated launch tests.** Four timing failures in one run:
  - `test_deadlines_ros`: a deadline cancel arrived after the trajectory
    ended.
  - `test_cancellation_recovery_ros`, twice: a cancel landed early on the
    Franka and late on the Robotiq.
  - `test_session_lifecycle_ros`, `test_h`: the motion had ended before
    recovery was first tried.

  That commit changed only the profile file, results and unit tests. The
  same tests passed in the runs immediately before and after. `test_h` was
  made robust (`d7b73ff`). The two pre-existing tests are unchanged and are
  **known intermittent under runner load**.
- **`f34ea53`, full checks.** The Ubuntu apt mirror was mid-sync during
  setup ("File has unexpected size"). This is infrastructure, not code.

## Demonstration

`python scripts/demo_conventional_grasping.py --output <dir>` runs four
ROS 2 scenarios in about 20 s and writes records and a summary. Nothing
binary is produced or committed. Results:

- both grippers on `cylinder_d50`: grasp stalled on the object, outcome
  UNKNOWN;
- Franka with no object: FAILURE;
- Robotiq with no object: UNKNOWN.

See `docs/simulation/demo.md`.

## Blockers and open decisions

None of these blocks the conventional baseline. All are recorded for the
next stage.

1. **No object evidence for the application.** Neither simulated gripper
   offers force, tactile or object sensing to the application, so the
   classifier cannot reach SUCCESS. An adaptive or memory policy will need
   an architecture decision on admissible evidence: a sensor model, or
   accepting UNKNOWN.
2. **Hold and stop.** These need a stop interface in the gateway or
   controller before they can be validated.
3. **Timing-sensitive launch tests.** `test_deadlines_ros` and
   `test_cancellation_recovery_ros` fail intermittently under CI load.
   Widening their margins, or a slower trajectory, is a separate change.
4. **Small evaluation set.** Two development and two held-out objects;
   retention is only measured headless. A larger object set and retention
   through the ROS 2 loop are needed before any comparison between policies.

## Pull request footers

The descriptions of PRs
[#1](https://github.com/aditya89bh/memory-aware-grasping/pull/1),
[#2](https://github.com/aditya89bh/memory-aware-grasping/pull/2) and
[#3](https://github.com/aditya89bh/memory-aware-grasping/pull/3) end with an
automatically added "Generated by Claude Code" footer. The development
environment appends it whenever a PR description is written, and it could
not be removed from this environment. It is reported here as required. No
Git history was rewritten, and no commit on this branch carries an
attribution trailer.

## Ready for the next stage

- The common gripper protocol and `GripperSession`, interchangeable for
  the Franka hand and Robotiq 2F-85.
- Typed records, evidence and the versioned classifier.
- Diagnostic JSON Lines records with run metadata. These are written only
  and never read back: no retrieval exists.
- The frozen conventional baseline (profiles 0.3.0) as the comparison
  baseline, with a reproducible tuning and held-out report checked in CI.
- The `conventional_grasp` node and launch file.
- The evaluator side (retention criterion, evaluation records, offline join
  by trial id), separate from the application.

Adaptive control and memory await the approved architecture specifications.

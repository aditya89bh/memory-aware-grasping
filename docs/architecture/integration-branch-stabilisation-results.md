# Integration branch stabilisation (assignment 04E)

Status: the integration branch `engineering/experience-memory-foundation`
carries 04A, 04B and 04C. A failing launch test on `96e084c` has been
investigated, its cause corrected, and the branch has been regression
tested. Nothing was merged into `main`, and `main` was not changed.

## 1. Branch integrity

| | |
|---|---|
| integration branch | `engineering/experience-memory-foundation` (remote) |
| head before 04E | `96e084c` (C40, 04C documentation) |
| head after 04E | the commit adding this document (the fix is `6532af6`) |
| `main` | `54b2070` (unchanged) |
| merge base with `main` | `f640e7e` (03D head) |
| commits ahead of `main` | 64 (63 at `6532af6`, plus this document) |
| commits behind `main` | 2: the merge commits `54b2070` (#4) and `1a2d154` (#2) |

The branch is ahead of `main` by these commits:

| assignment | range | commits |
|---|---|---|
| 04A adaptive sensing foundation | `f640e7e..7303e29` | 16 |
| 04B adaptive grasp controller | `7303e29..b6a762e` | 35 |
| 04C experience memory foundation | `b6a762e..96e084c` | 11 |
| 04E stabilisation | `96e084c..HEAD` | 2 (`6532af6` fix, this document) |

Merged work from earlier PRs is preserved:

- `main` has no content of its own. `git diff 54b2070 f640e7e` is empty, so
  `main`'s tree is the branch's base tree.
- PR #1 (`44da6bb`), PR #2's branch head (`0056e8d`) and PR #4's branch head
  (`f640e7e`, the second parent of `54b2070`) are all ancestors of the
  branch.
- The branch lacks only the two merge commits themselves, which add no
  content.

Nothing was omitted or overwritten:

- `7303e29`, `b6a762e` and `96e084c` are ancestors of the head, so no
  history was rewritten.
- No file under `results/` was deleted since `f640e7e`. The only modified
  results file is the `results/README.md` index.
- The frozen conventional profiles (`config/conventional_profiles.yaml`)
  and the frozen adaptive configuration 1.0.0 are unchanged.
- Every commit since `f640e7e` is by the same human author, and none
  carries a co-author or AI attribution trailer.

## 2. The CI failure on `96e084c`

### Correction

The 04C report said CI was green on the integration branch, but that held
only for `f3d5fb3` and `f8f5d33`. The final 04C commit `96e084c`
(documentation only) failed CI run 48706800069. The lint, type check and
unit test job passed. The repeated launch test job failed. The claim was
made without checking that run.

### Symptom

- 22 of the 23 launch tests passed.
- `test_adaptive_grasping_ros[robotiq_2f85]` failed on its third
  repetition (`--repeat until-fail:3`).
- The trial ended `invalid_observations: 11 consecutive unusable
  observations (measured, duplicate)` instead of `window_elapsed`.
- The failure came during the approach, right after opening. Both
  transitions carry simulation time 0.692 s and are 81 ms of monotonic time
  apart.

### Investigation

1. **What "duplicate" means.**
   - The controller polls its observation every `period_s` (0.01 s), timed
     by the monotonic clock.
   - The simulation publishes `/joint_states` at 100 Hz of simulation time
     (`update_rate: 100`), stamped in simulation time.
   - "measured, duplicate" means the adapter judged the joint state current
     (less than 1.0 s old against the node's simulation clock), and the
     velocity estimator saw the same stamp as the previous poll.
   - So no new joint state had arrived, and none was invalid, stale or out
     of range.
2. **Where the duplicates come from.** The stamp stayed at 0.692 s
   for at least 11 polls (more than 0.1 s of wall time).
   - The same CI log shows the gripper controller reporting "Goal reached"
     at 905.601 s. The gateway relayed the result 70 ms later (905.671 s),
     where it normally relays within a few milliseconds.
   - The whole runner stalled for about 0.1 s, just after the simulation
     had started (sim time 0.69 s).
   - The simulator runs at 100 % speed against wall time without real-time
     scheduling: "Could not enable FIFO RT scheduling policy" is logged on
     every CI start. While it is descheduled, simulation time and
     `/joint_states` both stop.
   - It is not the test fixture, because the test reads the same session
     interface as the benchmarks. It is not a ROS 2 publication defect
     either: every message is published, stamped and in order. And it is
     not a clock defect, because sim time and stamps agree.
3. **Local profiling.** A probe node in the test's configuration
   (`SingleThreadedExecutor` and `use_sim_time`, polling at 10 ms) counted
   repeated stamps and arrival gaps:

   | condition | joint states (Hz) | `/clock` (Hz) | longest joint-state gap | longest run of repeated stamps |
   |---|---|---|---|---|
   | idle | 100.0 | 498 | 23 ms | 1 |
   | 4 busy processes on 4 cores | 96.7 | 442 | 20 ms | 1 |
   | 8 busy processes on 4 cores | 92.7 | 387 | 24 ms | 2 |

   Steady CPU load does not cause the failure. A transient stall of about
   0.1 s does, and that is what the CI runner showed.
4. **Deterministic reproduction.**
   - The simulator process (`ros2_control_node`) was stopped with SIGSTOP
     for 150 ms during a trial, then resumed. This is the CI stall, made
     deterministic.
   - Before the fix, both grippers end with the exact CI reason. The
     Robotiq stops at stamp 0.690 → 0.730 in the approach. The Franka stops
     at 1.056, after its free-motion approach.
   - After the fix, both complete (`window_elapsed`). A 500 ms stop on the
     Robotiq also completes.
5. **Is the controller right to reject these samples?**
   - Rejecting them as observations is right: a repeated stamp gives no
     velocity, and no decision is taken from it. That behaviour is
     unchanged.
   - Counting them as lost observations was the defect.
     `max_invalid_observations` is documented as "consecutive invalid or
     stale samples". Counting wall-clock polls between messages turned it
     into an undeclared limit of about 0.1 s of wall time on scheduling
     jitter.
   - Observations are stamped, aged and differentiated in simulation time.
     While simulation time stands still, the gripper does not move and no
     observation is missing.
6. **Is the expected outcome wrong?** No. With observations that are
   all valid, the trial should reach `window_elapsed`. The test's
   expectation was left unchanged.

### Root cause

The adaptive controller counted "no new joint state since the previous
wall-clock poll" as an unusable observation, even when simulation time had
not advanced. A stall of about 0.1 s of wall time in the simulator process
or the runner therefore ended the trial with `invalid_observations`. It is
a genuine controller defect. CI load only exposes it.

## 3. Corrective change

`6532af6` *Count a repeated joint state as missing only once one was due*,
in `application/adaptive.py`:

- A repeated stamp now counts toward `max_invalid_observations` only when
  the node's clock has moved at least one sampling period past it, meaning
  a newer joint state was due (`_overdue`). Otherwise the poll neither
  counts nor resets the count.
- Invalid, stale, out-of-range and gap samples always count, as before.

The change weakens no check:

- A repeated stamp is still unusable: it gives no velocity and no decision.
- A stream that stops on a running clock ages one period per poll. It still
  ends the trial after `max_invalid_observations` + 1 polls, as before. A
  test checks this ("6 consecutive" with a limit of 5).
- A stopped simulation clock is still bounded, by the per-command execution
  deadline (5 s) and `max_duration_s` (15 s), both on monotonic time.
- No threshold, deadline, frozen parameter or test expectation changed.
- The conventional controller is not affected, because it does not use
  this path.

Regression tests are in `test/test_adaptive_controller.py`:

- `test_a_paused_simulation_is_not_a_loss_of_observations`
  - Both grippers. The simulation is paused for 30 polls of wall time,
    either during the approach or after contact, with a limit of 5.
  - All four cases fail before the fix with "6 consecutive unusable
    observations (measured, duplicate)" and pass after it.
- `test_a_stream_stopped_on_a_running_clock_still_ends_the_trial_early`
  checks that a stopped stream still ends the trial.

### Effect on recorded results

The recorded 04B results were produced before this fix. They were not
changed or re-run. Their recorded `invalid_observations` endings, by the
reason the controller recorded:

| run | `out_of_range` (genuine: Franka fingers past the joint range) | `measured, duplicate` (this defect) |
|---|---|---|
| tuning (12 candidates × 60) | Franka: 9 trials | 1 trial: Franka `hold30-frozen`, `cyl_s040_h060_m0050_f050-r0-down_10n` |
| development comparison run 3 | Franka: 3 trials | 0 |
| validation | Franka: 1 trial | 1 trial: Robotiq `cyl_s025_h060_m0250_f100-r0-down_5n` |

- **Tuning.** The affected trial belongs to a candidate that was not
  selected. The ranking is by trials retained: `hold30-slow` 59/60, then
  `hold30-frozen` 57/60. One trial cannot close that gap, so the frozen
  selection is unaffected.
- **Validation.** The affected Robotiq trial ended while opening, before
  any grasp. The evaluator labelled it `lost_during_load`, as it labelled
  the conventional trial of the same pair.
  - Robotiq adaptive retained 76/96 against conventional 77/96. One of
    the 20 adaptive failures was not a grasp at all.
  - Had the trial run, the adaptive count could have been at most 77/96.
  - The recorded conclusion still holds: the bounded hold-effort rule does
    not help the Robotiq. But the one-trial difference should not be read
    as the adaptive controller doing worse.
  - The validation figures in `adaptive-controller-results.md` are left as
    recorded, and this note qualifies them.

## 4. Regression results

All results below are on `6532af6`, local container, 4 cores.

| check | result |
|---|---|
| repository check (lint: ruff, mypy, flake8 and pep257 as in CI) | LINT-OK |
| unit tests (`grasping_control` and `grasping_simulation`, non-launch) | 946 passed (940 before + 6 new) |
| repository tests (`tests/`) | 72 passed |
| ROS 2 launch tests (`colcon test -R _ros$ --repeat until-fail:3`) | 23/23 passed, each 3 times (240 test cases, 0 failures, 7 skipped) |
| `test_adaptive_grasping_ros` (Franka and Robotiq), repeated | `--repeat until-fail:10`: 20/20 trials passed (10 per gripper) |
| the same under 4 busy processes on 4 cores | `--repeat until-fail:5`: 10/10 trials passed |
| real-simulator reproduction (SIGSTOP 150 ms, both grippers; 500 ms Robotiq) | `window_elapsed` (was `invalid_observations`) |
| memory persistence and retrieval (`test_experience_store`, `_similarity`, `_schema`, `_conversion`) | passed (part of the 946) |
| recording does not change decisions (`test_recording_does_not_change_decisions`) | passed |
| evaluator information never enters memory (`test_the_database_holds_no_evaluator_or_scenario_information`, `test_experience_recording_ros`) | passed |
| conventional profiles unchanged (`git diff f640e7e.. -- config/conventional_profiles.yaml`) | empty |
| historical results preserved (no deletion under `results/` since `f640e7e`) | none deleted |

## 5. CI status

| commit | run | lint, types, tests | launch tests ×3 |
|---|---|---|---|
| `f3d5fb3` | 48702204399 | passed | passed |
| `f8f5d33` | 48702616395 | passed | passed |
| `96e084c` | 48706800069 | passed | **failed** (this defect) |
| `6532af6` | 48735662173 | passed | **failed**: 5 other tests, see below; `test_adaptive_grasping_ros` passed 3/3 |
| this document | triggered by this commit | reported in the 04E final report | |

### CI run 48735662173 on `6532af6`

In this run, the fixed test `test_adaptive_grasping_ros` passed all 3
repetitions on both grippers. Five other launch tests failed. None of
them uses `application/adaptive.py`, and all five passed on `96e084c`'s
run and in every local repetition:

| test | failure |
|---|---|
| `test_cancellation_recovery_ros` | a recovery goal aborted (status 6) instead of succeeding (4) |
| `test_command_rejection_ros` | a goal at the limits aborted instead of succeeding |
| `test_grasp_cycle_ros` (Robotiq, servo) | a goal expected to abort succeeded |
| `test_adjustment_under_load_ros` | adjustment answered in 0.319 s and 0.441 s against a 0.3 s test bound |
| `test_session_lifecycle_ros` (Franka) | the deadline stop was 0.05 mm past its bound |

The runner was markedly slower than the one for `96e084c`:
- `test_deadlines_ros` took 14.9 s against 7.5 s;
- `test_effort_ros` took 14.8 s against 9.0 s;
- the job took 31 minutes.

These tests check gateway deadlines and response times against wall
time while the simulator runs without real-time scheduling. On a slow
runner they can miss. This is the same class of failure as the earlier
`test_cancellation_recovery_ros` flake. It is not caused by `6532af6` and
was not fixed here: no deadline or bound was relaxed.

The failed job could not be re-run from this environment (the GitHub
integration has no permission to re-run workflows). The commit that adds
this document starts a new run of the same code.

## 6. Remaining flaky tests and known limitations

Remaining flaky tests:

- `test_cancellation_recovery_ros`: "cancellation not confirmed", seen
  once in 04B CI and never reproduced locally (9/9).
- Wall-time deadline and response-time tests on a slow runner
  (`test_cancellation_recovery_ros`, `test_command_rejection_ros`,
  `test_grasp_cycle_ros`, `test_adjustment_under_load_ros`,
  `test_session_lifecycle_ros`): all five failed together in CI run
  48735662173 and never locally. Deciding whether to give the CI
  container more CPU, or to measure these bounds in simulation time, is
  an outstanding decision.
- `test_adaptive_grasping_ros`: `communication_failure` when an effort
  adjustment is answered after the 0.5 s adjustment deadline, seen once in
  04B CI. It is a deadline on wall time under CI load. The deadline was
  not relaxed.

Known limitations:

- The observation window (`window_s`) and the rest wait before closing are
  timed on monotonic time. While the simulation is paused, they pass with
  fewer simulated observations than their length suggests. This is
  pre-existing, shared with the conventional controller, and not changed
  here.
- The simulator runs without real-time scheduling in containers. Stalls
  of the simulation are still possible. They no longer end a trial, but
  they lengthen it.
- The reproduction stops the whole simulator process. A loss of only
  `/joint_states` on a running clock is covered by the unit test, not by a
  launch test.

## 7. Reproduction

```bash
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
scripts/check.sh   # or the CI lint steps
cd ros2_ws/src/grasping_control
PYTHONPATH=$PWD:$PWD/../grasping_simulation:$PYTHONPATH \
  python -m pytest -q $(ls test/test_*.py | grep -v '_ros.py$')
python -m pytest -q test/test_adaptive_controller.py -k "paused or stopped"
cd ../.. && ROS_DOMAIN_ID=91 colcon test --packages-select grasping_control \
  --ctest-args -R '_ros$' --repeat until-fail:3 && colcon test-result --verbose
ROS_DOMAIN_ID=92 colcon test --packages-select grasping_control \
  --ctest-args -R test_adaptive_grasping_ros --repeat until-fail:10
```

To reproduce the stall by hand:

1. Launch `gripper_control.launch.py` with `system:=robotiq_2f85
   object:=cylinder_d50 actuation:=force_pid`.
2. Run one `AdaptiveController` trial as in `test_adaptive_grasping_ros`.
3. 0.2 s after the trial starts, run `kill -STOP` on the
   `ros2_control_node` process, then `kill -CONT` 0.15 s later.

## 8. Outstanding decisions

1. **Merge.** Whether and how to integrate the branch into `main`. This
   needs explicit approval. No PR was opened and nothing was merged.
2. **Re-running affected trials.** Whether to re-run the two affected trials
   (tuning `hold30-frozen`, validation Robotiq) or the validation as a
   whole with the fixed controller. The tuning selection is provably
   unaffected. The validation is a one-time run, and re-running it would be
   a new experiment.
3. **Wall-time launch tests on slow runners.** Whether to measure the
   gateway's deadline and response-time tests in simulation time, or
   to give the CI job more headroom. Both touch frozen 02/03 behaviour
   and need approval.
4. **The CI job's repetition count.** Whether to keep `until-fail:3`.
   Three repetitions found this defect. More would cost CI time.

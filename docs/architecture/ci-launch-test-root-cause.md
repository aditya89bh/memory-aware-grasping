# Intermittent CI launch-test failures: root cause (05B C18)

Status: investigation complete for the two most frequent failures; the
mechanism is reproduced locally. The fixes (C19) and the regression results
(C20) are added to this document with them.

## 1. Question

The ROS 2 launch tests of `grasping_control` fail intermittently on the
GitHub-hosted runners and pass on rerun. The brief asked for the root cause
without assuming that overlapping test runs are responsible.

## 2. Data

- The last 200 workflow runs, with `gh run list`: 123 succeeded, 65 failed,
  11 were in progress and 1 failed to start.
- Logs of 40 failed runs were parsed:
  - 23 of them (10 to 11 December) failed before any test ran.
    `No CMAKE_C_COMPILER could be found` stopped the `grasping_interfaces`
    build. That was a CI environment problem, fixed in the workflow, and not
    test flakiness.
  - 1 was a real import-guard violation in 05A, since fixed.
  - The rest failed in launch tests.
- Launch-test failure counts:

  | test | failures |
  |---|---|
  | `test_cancellation_recovery_ros` | 11 |
  | `test_adjustment_under_load_ros` | 7 |
  | `test_session_lifecycle_ros` | 6 |
  | `test_grasp_cycle_ros` | 5 |
  | `test_adaptive_grasping_ros` | 4 |
  | `test_hold_ros` | 3 |
  | others | 1 or 2 each |

## 3. Hypotheses tested

**Overlapping test runs: rejected.**
- Failures occur in both CI jobs:
  - the checks job, `scripts/check.sh --ros`;
  - the repeated launch-test job, `--repeat until-fail:3`.
- Each job runs on its own VM.
- Within a job, ctest runs the tests one after another.
- Colcon started the `grasping_control` tests only after
  `grasping_simulation` had finished (timestamps of run 49282838715).
- No two simulators ran at the same time.

**A uniformly slow host per run: not supported.**
- Failing instances are not systematically slower than passing ones; many
  fail faster.
- Passing CI runs are about 4 times slower than the same tests locally.

**Competing CPU load on all cores: not sufficient.**
- Locally, on 4 cores with 4 busy loops, `test_adjustment_under_load_ros`
  passed every run.
- Its adjustment latency only doubled, to 0.04–0.09 s. CI shows 0.3–0.6 s.

**One core per test: not sufficient.**
- With the test pinned to one core (`taskset -c 0`) the latency was
  0.08–0.16 s, and all runs passed.

**CPU starvation, about a quarter of a core per process: reproduced.**
- `scripts/run_launch_test_starved.sh` pins the test, and three busy loops,
  to one core.
- Under it, `test_adjustment_under_load_ros` failed 2 of 3 runs with CI's
  signature, `AssertionError: 0.359... not less than 0.3`.
- Latencies were 0.25–0.36 s, in the range of CI's adjustment latencies:

  | | min | median | 90th percentile | max |
  |---|---|---|---|---|
  | CI, 80 samples | 0.006 s | 0.127 s | 0.41 s | 0.62 s |

  18 of the 80 CI samples exceeded 0.3 s.

## 4. Mechanism

**Diagnostics added for the investigation**

- `test_adjustment_under_load_ros` reports two more measurements (committed
  with the fix, C19):
  - the gateway's share of the latency, from the `latency` field of its
    answer;
  - the simulation time that passed during the round trip.
- The gateway logs any step of a goal or an adjustment that takes longer than
  0.1 s (`slow step: ...`).

**Findings under starvation** (one run)

| measurement | value |
|---|---|
| request to answer, at the test | 0.359 s |
| receipt to answer, at the gateway | 0.280 s |
| simulation time elapsed | 0.364 s |
| `/mujoco_ros2_control_node/set_parameters` round trips during the run | 0.10–0.19 s |
| trajectory dispatch after the goal started | 0.11–0.19 s |
| trajectory acceptance | 0.12–0.18 s |

**The mechanism**

1. On a starved host, the simulator keeps to real time:
   - the simulation time elapsed equals the wall time;
   - this matches the CI logs, where the load segments are scheduled every
     50 ms throughout.
2. The services the simulator process serves answer late:
   - its parameter service;
   - the controller's action server.
3. Two gateway paths make such a call:
   - an effort adjustment sets the PID output clamp through
     `/mujoco_ros2_control_node/set_parameters`;
   - a `force_pid` goal does the same before it sends its trajectory.
4. So, on a slow runner:
   - effort adjustments take longer in both wall time and simulation time;
   - the trajectory reaches the controller later after the goal is accepted.

**This is a property of the test system, not a gateway fault.** The gateway
still enforces its deadlines and still reports late answers as late.

**The tests failed because each assumed one of these round trips was short:**

- `test_adjustment_under_load_ros`.
  - Its latency limit (one 50 ms load segment plus 0.25 s for "the
    gateway's own time") includes the simulator's parameter service.
  - That service alone took up to about 0.3 s.
- `test_cancellation_recovery_ros`, `test_controller_lost_during_execution`.
  - The test waits a fixed 0.05 s after the goal is accepted, then
    deactivates the controller.
  - In the failing CI runs the controller was deactivated before the gateway
    had sent its trajectory. Run 49212593900, Franka:

    | event | time |
    |---|---|
    | switch completed | 819.161 |
    | trajectory sent | 819.913 |
    | rejection reported | 820.204, 1.03 s after the switch |

  - The controller then rejected the trajectory ("Can't accept new action
    goals. Controller is not running"). So the test measured a rejection,
    not the loss of a controller during execution, against a 1.0 s limit
    meant for the loss.
  - Across the 40 failed-run logs, 72 instances of this test:

    | what happened | instances | failed |
    |---|---|---|
    | the controller was deactivated during execution | 38 | 0 |
    | the controller was deactivated before the trajectory arrived | 28 | 12 |
    | not classified (other assertions) | 6 | 6 |

    So 16 runs "passed" without testing the scenario they name.

## 5. Other failing tests

These share the pattern but were not reproduced under starvation in the time
available. They are reported, not fixed:

- `test_grasp_cycle_ros`:
  - Robotiq servo, "4 != 6": a release goal ended before the one replacing
    it 0.05 s (wall) later arrived;
  - Franka `force_pid`, "6 != 5".
  - Two starved runs passed.
- `test_session_lifecycle_ros`:
  - test c: the fingers moved further than expected under a 0.4 s
    wall-clock deadline;
  - test h: the fingers had stopped before recovery was first tried.
- `test_adaptive_grasping_ros`, Robotiq: the episode ended as
  `invalid_observations` or `communication_failure` instead of
  `window_elapsed`.
- `test_hold_ros`, `test_controller_deactivation_ros`, `test_gateway_ros`
  (speed versus duration): one to three failures each.
- `rcl_shutdown already called` errors at gateway shutdown appear in passing
  runs too. They are not a cause of failure.

All of them assert a wall-clock bound on, or race against, a chain that
crosses the simulator process. On a starved runner the duration of that
chain varies by hundreds of milliseconds.

## 6. Fixes (C19)

Each fix makes the test measure the property it names. No limit was raised,
and no assertion was removed.

**`test_adjustment_under_load_ros`**

The limit of one load segment plus 0.25 s now applies to what it was written
for: the round trip without the simulator's parameter call. The whole round
trip must still end within the request's deadline (2.0 s), after which the
client stops waiting.

- `AdjustEffort.srv` gains a response field, `actuation_latency`.
  - It is the wall time of the gateway's parameter call alone, NaN if no call
    was made.
  - It is part of `latency`.
- `EffortAdjustmentResult` carries it as `actuation_latency_s`.
- The gateway reports the duration it measured for that call.
- Earlier answers without the field are not affected: the field is
  appended.
- The test also records `gateway_latency_s`, `actuation_latency_s` and
  `sim_elapsed_s` for every trial.
- A probe of the simulator's `get_parameters` service was tried first and
  rejected. It answered in 0.007 s while the gateway's `set_parameters` call
  took 0.196 s, so it is no proxy for the set call.

**`test_cancellation_recovery_ros`, `test_controller_lost_during_execution`**

The controller is now deactivated only once the fingers have moved 5% of
the stroke, that is, once the controller executes the goal. That wait has a
limit of 5 s, with a named assertion if it is exceeded. It replaces the fixed
0.05 s wait.

The checks are unchanged:
- the outcome;
- the 1.0 s limit from the switch for `force_pid`;
- for `servo`, the execution deadline counted from the goal's acceptance.

**Diagnostics**

The gateway's `slow step` log (C18) stays as diagnostics for later runs.

## 7. Regression (C20)

Local runs with `scripts/run_launch_test_starved.sh`, after the fixes:

| test | starved (1 core, 3 busy loops) | 4 cores, idle |
|---|---|---|
| `test_adjustment_under_load_ros` | 4 of 4 passed | 1 of 1 passed |
| `test_cancellation_recovery_ros` | 2 of 2 passed | 1 of 1 passed |
| `test_effort_adjustment_ros` | | 1 of 1 passed |

Before the fixes, the adjustment test failed 2 of 3 starved runs.

Adjustment latencies under starvation, after the fixes (8 adjusted trials):

| measurement | range |
|---|---|
| total | 0.18–0.35 s |
| parameter call | 0.10–0.29 s |
| the rest | 0.03–0.10 s, against the 0.30 s limit |

The whole launch-test suite also passed twice, locally, on 4 idle cores:
`colcon test --packages-select grasping_control --ctest-args -R '_ros$'
--repeat until-fail:2`. All 24 tests passed both repetitions, and
`colcon test-result` reports 2963 tests, 0 errors, 0 failures.

**CI regression step**

The repeated launch-test job gains a step that runs
`test_adjustment_under_load_ros` and `test_cancellation_recovery_ros` twice
each under `scripts/run_launch_test_starved.sh`. The script now exits
non-zero if any run fails, and its logs are kept with the job's test
reports.

On the runners the test shares one core with one busy loop, not three: the
runners are already about four times slower than the development host.

Repeated CI runs are reported in the 05B results document (C22).

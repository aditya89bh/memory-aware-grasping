# Adaptive grasp controller: results

Engineering assignment 04B ("Adaptive Grasp Controller"), branch
`engineering/adaptive-grasp-controller`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open.

- Every number comes from the MuJoCo models through ROS 2. **None is a
  claim about the real Franka hand or Robotiq 2F-85, and nothing here is a
  physical safety guarantee.**
- The adaptive controller is bounded and rule-based. It reads only the
  trial's own joint positions (through the production sensing interface)
  and the gateway's answers: never simulator ground truth, evaluator data
  or earlier trials. No experience memory is used.
- Hold, stop and slip detection are still not advertised. "Potential
  contact" and "potential loss" are indications, not confirmed physical
  events; post-load retention evidence is indirect.
- Tuning used development scenarios only; the configuration was frozen
  before any validation trial. The reserved evaluation split was not run.
  The frozen conventional profiles (0.3.0) are unchanged.

## Branch

Based on `engineering/adaptive-sensing-foundation` at `7303e29` (04A).
Nothing was merged into `main`, and the research branch was not touched.

## Commits

| Task | Commit | |
|---|---|---|
| C01 | `bc494eb` | production position observations, calibration |
| C02 | `e830725` | finite-difference velocity |
| C03 | `6568d6c` | potential contact |
| C04 | `8eeaefa` | potential loss, indirect retention evidence |
| C05 | `86ed39d` | sensing pipeline tests and replay |
| C06 | `b3f7198` | typed effort-adjustment request (`grasping_interfaces`) |
| C07 | `0ffbf72` | effort adjustment through the gateway |
| C08 | `96288ec` | ownership and lifecycle |
| C09 | `2901f23` | step, rate and deadline bounds |
| C10 | `a88a1d3` | segmented loads (simulator no longer blocked) |
| C11 | `23f6fee` | adjustment under load |
| C12 | `d13c4df` | policy interface |
| C13 | `1b4a095` | adaptive configuration |
| C14 | `fc99abf` | state machine |
| C15 + C17 | `45c9105` | contact-aware gripping and terminations (combined: they share the closing and observation loop) |
| C16 | `e7fe1bb` | hold-effort rule |
| C18 | `b44e17a` | execution records |
| C19 | `f56a84e` | benchmark |
| additional | `3dfd707` | configuration check fix found while declaring the tuning |
| C20 | `f6bf785`, `0e4765e` | predeclared search, then tuning results and freeze |
| C21 tool | `edb1de0` | paired comparison |
| C23 | `cee4973` | demo |
| C21 | `7034257` | conventional comparator, development |
| additional | `694f4a2`, `09edd05` | invalidated adaptive runs 1 and 2, kept as recorded |
| additional | `b81415e`, `d17010f` | the two false-contact fixes |
| C21 | `34f73cd` | adaptive run 3 and comparison |
| additional | `002c260` | adaptive launch test |
| C22 | `5777694` | validation |
| additional | `8754d45` | CI compilers |
| additional | `cac72c8` | observation-boundary test: the gateway's adjustment bookkeeping |
| additional | `9794111` | effort-adjustment test: adjust while the trajectory executes |
| C40 (04B part) | this page | results record |

## Summary

| Part | Outcome |
|---|---|
| A. Production sensing (C01-C05) | position observations, velocity, contact (stall/velocity drop, gated at the stop) and potential-loss detection; two closed-loop false-contact defects found in the benchmark and fixed |
| B. Adaptive execution (C06-C11) | in-grasp **effort-limit adjustment** through the gateway, bound to the owning goal, bounded by step, rate and deadline; speed only changes by a new goal in free motion; hold, stop and slip detection not advertised |
| C. Controller (C12-C18) | deterministic, bounded, rule-based: free-motion approach, contact detection, one hold-effort rule, observation, explicit terminations; structured records; no memory |
| D. Benchmark and tuning (C19-C20) | concurrent-load benchmark on scenario set v2; predeclared bounded tuning on development; frozen 1.0.0 |
| E. Development (C21) | Franka 175 vs 167/180 retained; Robotiq 155 vs 161/180 |
| F. Validation (C22) | Franka 95 vs 90/96; Robotiq 76 vs 77/96 |
| G. Demo (C23) | both grippers, both policies, 16 trials |

## A. Production sensing (C01-C05)

`grasping_control.sensing`, promoted from the 04A prototypes:

| Module | What it gives |
|---|---|
| `observations` | `PositionObservation`: simulation stamp, age, receipt time, native unit, raw value (never clipped), adapter validity, provenance |
| `calibration` | per-gripper closed-stop calibration measured in 04A, versioned in `config/adaptive_sensing.yaml` |
| `velocity` | finite-difference velocity at 50-100 Hz over the simulation stamps; duplicate, out-of-order, decimated or gapped samples give no value with a reason; invalid or stale data resets |
| `contact` | potential contact: a 50 ms stall or a velocity drop below half the reference speed, short of the target and gated at the calibrated closed stop |
| `retention` | potential loss after the fingers stopped; post-load evidence `consistent_with_retention` only from valid observations short of the stop, always indirect and unconfirmed |

`benchmarks/adaptive_sensing/production.py` replays the 378 recorded
development trials (nominal, 50 Hz, quantised, degraded): contact 352/352
with no early detection and no false alarm, losses 14/14; 12 Robotiq loss
indications on the 40 mm sphere, which creeps into the closed-stop gate
under load.

The replay did not exercise two conditions of the closed loop, found in
the development benchmark (section E) and fixed:

1. `b81415e`: a closing command's start sample was taken while the
   fingers still settled after the opening; that settling counted as
   motion and the delayed trajectory start as a 50 ms stall. A closing
   command now starts from fingers at rest (`_at_rest`, at most 0.5 s,
   recorded).
2. `d17010f`: after the opening overshoot the fingers creep back open;
   the stall detector counted that opening-direction drift as motion.
   Only motion **toward the target** beyond the stall tolerance now arms
   the stall detector.

Both are unit-tested (a settling start with a delayed trajectory; drift
away from the target followed by a pause) and fail without their fix.

## B. Adaptive command execution (C06-C11)

| Operation | Status |
|---|---|
| Effort-limit adjustment of the executing grasp | **supported**: `/gripper/adjust_effort` (`grasping_interfaces/AdjustEffort`) sets the PID output clamp of the named goal and nothing else (no new trajectory, no preemption) |
| Effort-limit adjustment of a retained grasp (succeeded goal, target still commanded) | **supported** until another goal starts |
| Speed change | only by a new goal in free motion (the approach/contact split); no in-trajectory speed change |
| Hold, stop | **not advertised** (unchanged since 03C) |
| Slip detection | **not available**; losses are detected after the fact |

Ownership and bounds (`gateway.EffortArbiter`, `adjustment`):
adjustments are bound to the goal that owns the gripper; refused for
another goal (`not_owner`), no goal, a goal being cancelled, after a
timeout or execution failure (`recovery_required`), while another
adjustment is in flight or the current limit is unknown (`conflict`),
from a stale expected limit, for a duplicate id, beyond
`effort_max_step` (default 60 % of the range), more often than every
0.1 s, or with a deadline the gateway cannot meet. An unanswered request
expires (`deadline_expired`) and leaves the limit **unknown** until a late
answer arrives. An acknowledgment states that a limit was set, never a
force or a grip. These limits are provisional engineering limits, not
hardware-derived ones.

Measured through ROS 2 (evaluator only, `test_adjustment_under_load_ros`,
`cylinder_d50`, 5 N reference load): Franka 20 -> 40 N in 54 ms, Robotiq
2.5 -> 5.0 N*m in 87 ms, with no force dip, no overshoot and no finger
opening. Loads are now applied as segmented 50 ms wrenches
(`SegmentedLoad`), because the wrench plugin blocked every simulator
service, including the PID parameters, for a load's whole duration.

## C. Controller architecture (C12-C18)

- `application.policy`: `GraspPolicy` (`describe`, `run`) for the kinds
  `conventional`, `adaptive` and a reserved, unimplemented
  `memory_aware`; `PolicyDescription` refuses any use of experience
  memory. The conventional controller implements it unchanged; trial
  records gain a `policy` entry (`conventional-grasp-record/2`).
- `application.adaptive_config` and `config/adaptive_controllers.yaml`
  (`adaptive-grasp-config/1`): initial parameters (the frozen
  conventional profile's), the bounded rules and every limit, checked
  against the session's capabilities and the gateway's range before any
  motion. The seed (`adaptive_controllers_seed.yaml`, 0.1.0) behaves as the
  conventional baseline.
- `application.adaptive_state`: a deterministic state machine
  (INITIALISING, OPENING, APPROACHING, POTENTIAL_CONTACT, OBSERVING,
  ADJUSTING, COMPLETED, RECOVERY_REQUIRED) with a fixed transition table.
- `application.adaptive.AdaptiveController`:
  1. open to the declared category's aperture;
  2. optionally close at the approach speed (a MOVE) to the category's
     largest declared width plus a margin, then grasp the rest at the
     contact speed: the only speed change, always in free motion; a
     potential contact during the move ends the trial
     (`contact_during_approach`);
  3. at a potential contact the closing ends where it is: no new
     trajectory under load; reaching the target or the closed stop is an
     empty closure (`no_contact`);
  4. once the fingers settled, the only effort rule (C16) moves the limit
     toward the hold effort in bounded steps; nothing else changes the
     effort (not an UNKNOWN outcome, not finger motion, not earlier
     trials);
  5. observe over the window with the last target commanded (not a
     verified hold); a potential loss ends the trial; the outcome is
     classified exactly as the conventional controller's.
- Terminations (C17): failed or unresolved command, empty closure,
  potential loss, unanswered adjustment (limit unknown), too many
  consecutive unusable samples, maximum duration. Nothing is released or
  re-grasped after any of them.
- Records (C18): `adaptive-execution-record/1` keeps the observations
  used, the decisions with the sample each was made from, the
  transitions, the adjustments as requested and answered, the initial and
  final parameters and the termination. Application data only.

## D. Benchmark, tuning and freeze (C19, C20)

`benchmarks/adaptive_grasping/benchmark.py` runs either policy through the
full ROS 2 and MuJoCo stack on scenario set v2 (anchored support), with
the same observations, limits, task context and budgets. The comparator
is versioned separately (`conventional-concurrent-load-comparator/1`):
in the 03D benchmark the load followed the grasp result; here the load
starts 0.2 s (simulation) after the grasp ended or the policy finished,
**while the policy is still observing**, as a segmented load. The
historical 03D baseline results are kept; the conventional controller was
re-run under the new conditions as its own comparator. Trials are
classified with criterion v2 (evaluator only). A release problem
relaunches the simulation for the rest of the group (`relaunches`,
`problems` in `run.json`).

Tuning (`tuning.yaml`, declared before any run; `tune_adaptive.py`):
development split, repetition 0 (60 trials per gripper and candidate);
Franka hold {20, 30, 40} N, Robotiq hold {2.5, 3.5, 4.5} N*m, contact speed
frozen or slow. Selection: exclude candidates with more invalid
evaluations or execution problems than the seed; most retained; ties to
the lower effort, then the frozen contact speed; a candidate must retain
strictly more than the seed.

Results (`results/adaptive_grasping/tuning`, `selection.json`), retained
of 60 per candidate:

| Candidate | franka_hand | Candidate | robotiq_2f85 |
|---|---|---|---|
| hold 20 N, frozen (seed) | 55 | hold 2.5 N*m, frozen (seed) | 51 |
| hold 30 N, frozen | 57 | hold 3.5 N*m, frozen | **52 (selected)** |
| hold 40 N, frozen | 57 (excluded) | hold 4.5 N*m, frozen | 52 (excluded) |
| hold 20 N, slow | 55 | hold 2.5 N*m, slow | 51 |
| hold 30 N, slow | **59 (selected)** | hold 3.5 N*m, slow | 51 |
| hold 40 N, slow | 57 | hold 4.5 N*m, slow | 52 |

"Excluded": more invalid evaluations or execution problems than the seed.
The Robotiq selection gains **one** trial over
the seed, within the run-to-run noise; it was selected because the
predeclared rule says so, not because it is a demonstrated improvement.

Frozen as 1.0.0 (`config/adaptive_controllers.yaml`) before any
validation trial. The tuning ran before the two sensing fixes of section
A; the selection was not repeated after them (the fixes remove false
detections, they do not change a parameter).

## E. Development comparison (C21)

Adaptive run 3 (frozen 1.0.0, after both sensing fixes) against the
conventional comparator, paired over all 360 development trials
(`results/adaptive_grasping/development/comparison.json`). Runs 1 and 2
are kept as recorded and invalidated (`adaptive_run1_*`, `adaptive_run2_*`,
with `INVALIDATED.md`): 29 and 23 false `contact_during_approach` on
Franka.

| | franka conv. | franka adapt. | robotiq conv. | robotiq adapt. |
|---|---|---|---|---|
| retained (criterion v2) | 167/180 | **175/180** | **161/180** | 155/180 |
| invalid evaluations | 2 | 3 | 2 | 2 |
| other classifications | 10 lost during load, 1 excessive | 2 excessive | 15 excessive, 2 lost during grasp | 18 excessive, 5 lost during grasp |
| mean duration (s) | 2.85 | 3.69 | 3.05 | 3.14 |
| mean grasp effort limit | 20 N | 29.8 N | 2.5 N*m | 3.48 N*m |
| trials adjusted / adjustments | 0 / 0 | 177 / 177 | 0 / 0 | 180 / 180 |
| median / mean load displacement (mm) | 0.11 / 7.08 | 0.08 / 0.32 | 0.19 / 15.9 | 0.22 / 57.8 |
| execution problems | 12 release problems | 3 (invalid observations, release refused) | 0 | 8 potential-loss terminations |
| terminations | - | 177 window, 3 invalid observations | - | 172 window, 8 potential loss |
| repetitions 1-2 (untuned) | 111/120 | 117/120 | 109/120 | 104/120 |

Corrective actions: every trial detected a potential contact (360/360);
357 settled and were adjusted (353 adjustments acknowledged), 8 Robotiq
potential losses ended a trial, 3 Franka trials ended with invalid
observations. No speed change other than the planned Franka approach/contact
split; no false approach contact.

Paired changes:

- **franka_hand**: 11 pairs retained only by the adaptive controller, 3
  only by the conventional one. 9 of the 11 are `lost_during_load ->
  retained` under the 10 N downward load (50-300 g objects, friction 0.5):
  the 20 N grasp slides, the 30 N hold does not. The 3 losses are invalid
  evaluations: the fingers ended past the joint range (out_of_range), the
  adaptive trial stopped with invalid observations and the release was
  refused (the gripper then needed a relaunch). Raising the effort past the
  frozen 20 N moves Franka closer to the model's soft closed limit; the
  Franka physical model was not changed.
- **robotiq_2f85**: 6 pairs retained only by the conventional controller,
  none only by the adaptive one. They are on the 25 and 40 mm cylinders
  and the tall box: with the 3.5 N*m hold the object is displaced
  excessively (4), lost during the grasp (1) or the evaluation is invalid
  (1). The raised Robotiq torque makes
  retention **worse** on these development objects; the +1 trial of the
  tuning was noise.

**Finding.** With the available feedback (joint positions only; no force,
tactile or slip signal), the only corrections the controller can make
are a speed split in free motion and one bounded effort increase after a
potential contact. On Franka this effort increase removes most losses
under the heaviest load; on Robotiq it does not help and costs some
trials. The adaptive controller cannot detect slip before a loss and
cannot react to the load itself: every correction is decided before the
load. This is reported as a research finding; no extra signal or
rule was added.

## F. Validation (C22)

Both policies on all 192 validation scenarios (96 per gripper), once,
after the freeze and the development comparison; no parameter changed
(`results/adaptive_grasping/validation/`, `comparison.json`). The reserved
evaluation split was not run.

| | franka conv. | franka adapt. | robotiq conv. | robotiq adapt. |
|---|---|---|---|---|
| retained | 90/96 | **95/96** | **77/96** | 76/96 |
| invalid evaluations | 0 | 1 | 1 | 3 |
| other classifications | 6 lost during load | - | 11 excessive, 4 lost during load, 3 lost during grasp | 13 excessive, 3 lost during load, 1 lost during grasp |
| mean duration (s) | 2.63 | 3.44 | 2.80 | 2.89 |
| trials adjusted | 0 | 95 | 0 | 95 |
| median / mean load displacement (mm) | 0.11 / 43.4 | 0.09 / 0.21 | 0.32 / 20.9 | 0.31 / 19.1 |
| release problems (relaunches) | 6 | 1 | 0 | 0 |
| retained only by this policy | 1 | 6 | 2 | 1 |

Franka: the 6 pairs retained only by the adaptive controller are the 10 N
downward load on the 300 g box and the 50 g cylinder (friction 0.5), lost
under 20 N. The one the conventional controller retained alone is again a
Franka trial whose fingers ended past the joint range (invalid
observations, release refused). Robotiq: the 25 mm cylinder is displaced
excessively under the 3.5 N*m hold (2 pairs); one 250 g cylinder is
retained only under it. The direction matches development: the bounded
hold-effort rule helps Franka under the heaviest load and does not help
Robotiq. 96 trials per gripper is a preliminary validation, not a
statistically powered evaluation.

## G. Demo (C23)

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ROS_DOMAIN_ID=<free domain> python scripts/demo_adaptive_grasping.py
```

Runs both policies through the full ROS 2 and MuJoCo loop on two
development objects per gripper (`cyl_s040_h060_m0250_f050`,
`box_s030_h050_m0300_f050`) under `down_10n` and `lateral_2n5`,
repetition 0, each policy in its own ROS domain (140 and up), and prints
what each controller did beside the evaluator's label. Recorded run
(about 3 minutes):

| trial | policy | termination | effort limit | adjustments | application | evaluator |
|---|---|---|---|---|---|---|
| franka box down_10n | conventional | - | frozen 20 N | 0 | unknown | lost_during_load |
| franka box down_10n | adaptive | window_elapsed | 30 N | 1 | unknown | retained |
| franka box lateral_2n5 | both | | | | unknown | retained |
| franka cyl down_10n | conventional | - | frozen 20 N | 0 | unknown | lost_during_load |
| franka cyl down_10n | adaptive | window_elapsed | 30 N | 1 | unknown | retained |
| franka cyl lateral_2n5 | both | | | | unknown | retained |
| robotiq (all four) | both | window_elapsed (adaptive) | 2.5 / 3.5 N*m | 0 / 1 | unknown | retained |

The application outcome is `unknown` in every trial: no retention sensor
exists, and completion is not success.

## H. Tests and CI

- Unit tests (`grasping_control`, without the launch tests): 846 passed;
  repository tests (`tests/`): 72 passed; lint (ruff, strict mypy,
  ament_flake8, pep257, copyright) clean.
- New or extended for 04B: `test_sensing_*` (observations, velocity,
  contact, retention, pipeline), `test_effort_adjustment`,
  `test_effort_arbitration`, `test_grasp_policy`, `test_adaptive_config`
  (seed and frozen files, executable approaches), `test_adaptive_state`,
  `test_adaptive_controller` (including the settling-start and
  opening-drift regressions), `test_adaptive_records`,
  `tests/test_adaptive_demo.py`.
- Launch tests (isolated ROS domains): `test_effort_adjustment_ros`,
  `test_adjustment_under_load_ros`, and `test_adaptive_grasping_ros` (the
  frozen adaptive controller end to end on both grippers). The CI job runs
  every launch test three times (`--repeat until-fail:3`); timing
  assertions were not relaxed.
- **CI was red from `b3f7198` to `5777694`.** `grasping_interfaces` (a
  rosidl package) needs C and C++ compilers, which the plain Ubuntu CI
  image lacks; the local environment had them, so this was not noticed
  until the end of the assignment. Fixed by installing `g++` in
  `scripts/setup_dev_environment.sh` (a build tool; no pinned dependency
  changed). The first build that ran (`8754d45`) then
  showed four launch-test failures: the observation-boundary test's key
  set predated the adjustment bookkeeping (fixed, `cac72c8`); the
  effort-adjustment test raised the limit just after the grasp goal had
  ended on a slow runner (fixed by adjusting while the trajectory
  executes, `9794111`); the adaptive launch trial's late adjustment
  answer (open questions); and `test_cancellation_recovery_ros` once
  reported "cancellation not confirmed" (JTC did not confirm the cancel
  within the timeout; 9 of 9 local runs pass, 04B did not change the
  cancel path; left unchanged and recorded as intermittent). CI run
  48698001689 on `9794111`: both jobs green, every launch test passed
  three times.

## Reproduce

```bash
python benchmarks/adaptive_grasping/benchmark.py --policy conventional --split development --output <dir>
python benchmarks/adaptive_grasping/benchmark.py --policy adaptive --split development --output <dir>
python benchmarks/adaptive_grasping/compare_policies.py --conventional <dir> --adaptive <dir> --output comparison.json
python benchmarks/adaptive_grasping/tune_adaptive.py
```

Each run needs a ROS domain of its own (`ROS_DOMAIN_ID`).

## Open questions

- **Robotiq hold effort.** The tuning chose 3.5 N*m by a one-trial margin;
  development and validation both show it does not help and costs a few
  trials. Keeping the predeclared selection was deliberate; whether the
  Robotiq controller should keep its seed hold (2.5 N*m, the conventional
  behaviour) is a decision for review, not something changed after
  validation.
- **Franka past the joint range.** At 30 N, a Franka finger pair that
  loses the object travels past the soft closed limit; observations
  become invalid, the trial ends and the release is refused (3
  development trials, 1 validation trial). The Franka model was not
  changed (it needs separate approval and baseline revalidation).
- **No slip or force signal.** Every correction is decided before the
  load; nothing reacts to the load itself. A memory-aware controller
  could choose the hold effort per object before the grasp, but with the
  current signals it cannot see more during the grasp than this
  controller does.
- **Command start latency.** After the opening, the next trajectory does
  not move the fingers for about 200 ms (a plant or controller-manager
  latency seen in both adaptive runs that were invalidated). The controller
  now tolerates it; its cause was not investigated.
- **Adjustment deadline on a loaded host.** In CI (`8754d45`) the Robotiq
  adaptive launch trial ended `communication_failure`: the gateway applied
  the 2.5 -> 3.5 N*m adjustment, but its answer arrived after the frozen
  0.5 s `adjustment_deadline_s`. The controller took the designed path
  (limit unknown, recovery required, nothing released). The test still
  requires the timely path; whether the deadline should be longer is a
  configuration change that needs a re-freeze, so it is left for review.
- Outcomes stay `unknown`: retention is never confirmed by the
  application, only by the evaluator.

# Comparative evaluation of the four policies: E1 and E2 (06A)

Branch `engineering/comparative-evaluation`, from
`engineering/software-only-memory-activation` at `9c59d8e`. Not merged.

This report covers the paired comparison of the four existing policies:

* `conventional`: the frozen conventional controller.
* `adaptive`: the frozen adaptive controller.
* `memory_aware`: the adaptive controller with initial parameters from the
  simulation-supervised memory.
* `adaptive_matched_fixed`: the adaptive controller at one fixed initial
  effort, chosen once from the same history.

It reports two conditions:

* **E1.** Development tasks, repetitions 1 and 2 (in-sample for memory).
* **E2.** The eight validation objects, all repetitions (out-of-sample
  objects).

Every number below comes from
`benchmarks/memory_aware_experiment/comparative.py`. The full tables are in
`results/memory_aware_experiment/E1/comparative.md` and
`results/memory_aware_experiment/E2/comparative.md`. Every value is in the
`comparative.json` next to them.

**The method is simulation-supervised.** Retention is judged offline by
criterion v2 in MuJoCo. No evaluator data reaches a running controller.
Nothing here is a hardware result.

## 1. What was done

| Scope item | Result |
|---|---|
| CI before starting | Run 49496653442 on `9c59d8e`: both jobs passed. |
| 1. E1 on the existing frozen manifest | 960 trials, every pair complete. The run used a worktree at `9c59d8e`, under the unchanged manifest `e1fba6ee…5619`. |
| 2–3. Task inputs v2.0.0 | `task_inputs_v2.yaml` declares the eight validation objects. Every property carries its provenance: catalogue, split, version introduced, and "externally supplied task information, declared before the grasp". |
| 4. No hidden simulator properties | v2 declares only `declared` or `estimated` values, and never a `measured` one. The two shared objects (`cube_40`, `cylinder_d50`) keep friction unavailable, as v1 does for its shared objects. Tested in `test_task_inputs_v2.py`. |
| 5. Development inputs preserved | `task_inputs_v1.yaml` is unchanged and regenerates byte-identical. Every v1 object and load is identical in v2. |
| 6. Versioned E2 manifest | `frozen_E2/experiment_manifest.json`, content SHA-256 `cf5e11f4…0bcc1`, created at `a9cc87d`. It names condition E2 and task inputs v2, and refuses other conditions and other task inputs. |
| 7. Invariance | No diff since `9c59d8e` in controller code, configuration or simulation. History SHA-256 values are unchanged. Selection, eligibility and adaptive configuration hashes are identical in both manifests. See `frozen_E2/README.md`. |
| 8. E2 after the manifest and leakage checks | The task-input, manifest and supervision-leakage tests passed (33). E2 ran from a worktree at `03a097c`. |

Nothing listed under the restrictions was changed:

* the selection thresholds, effort band, criterion v2 and the comparator;
* no sensors were added, and nothing was tuned or rerun against E1 or E2;
* no reserved runs, no cross-gripper transfer, no merge.

### Post-manifest changes to the offline analysis

After the E2 manifest was created, I made two changes to
`comparative.py`. Neither affects a run: E1 and E2 ran from their manifest
revisions, and `comparative.py` reads only finished records.

* `ce74e26` corrects the origin classification. An advisory "indirect
  negative" finding was counted as failure evidence, but on Franka it is
  the history's own invalid evaluation. Each finding is now resolved
  through the labelling record.
* `dda8297` adds the identical-configuration comparison (section 4).

Consequently, the branch head no longer verifies against the E2 manifest's
`benchmarks/memory_aware_experiment` tree. The revision that does is
`03a097c`.

## 2. Statistical method

* **Denominator.** Each rate uses the planned pairs. An invalid evaluation
  counts as non-retained in the primary rate. It is also reported
  separately, together with the rate over valid evaluations.
* **Retention intervals.** Wilson 95 % interval for each proportion.
* **Paired retention differences.** Every pair of policies over the
  complete pairs, with the Newcombe (1998, method 10) hybrid-score 95 %
  interval for paired proportions. An exact two-sided sign test on the
  discordant pairs is reported descriptively. The same difference is also
  given over the pairs in which neither evaluation is invalid.
* **Paired effort and duration differences.** Mean with a
  normal-approximation 95 % interval, descriptive.
* **No multiplicity correction and no pre-registered primary test.** The
  counts are small: one discordant pair moves a rate by 0.8 % (E1) or
  1.0 % (E2). No interval should be read as confirmatory.
* **Physical non-retention** is every criterion-v2 class other than
  `retained` and `invalid_evaluation`.
* **Execution failures** use the existing `compare_policies.py` definition:
  a failed command status, a release problem, or `recovery_required`. They
  can coincide with physical non-retention.
* **Origin of an effort change** (memory_aware only). The decision's
  supporting, rejected and negative-evidence items are looked up in the
  history's labelling record. The classes are:
  * `comparable_failure_evidence`: at least one item is a supervised
    failure.
  * `missing_or_invalid_history_trials`: no failure, but the task's
    five-effort history grid has an invalid evaluation or an unstored
    trial, or the decision saw an invalid evaluation.
  * `distribution_of_successes`: neither.

## 3. Retention

The denominator is the planned pairs. An invalid evaluation counts as
non-retained here and is also shown on its own. Every pair is complete in
both conditions.

| Condition | Gripper | Pairs | conventional | adaptive | adaptive_matched_fixed | memory_aware |
|---|---|---:|---|---|---|---|
| E1 | Franka | 120 | 112 (93.3 %, [87.4, 96.6]) | 120 (100 %, [96.9, 100]) | 119 (99.2 %, [95.4, 99.9]) | 120 (100 %, [96.9, 100]) |
| E1 | Robotiq | 120 | 107 (89.2 %, [82.3, 93.6]) | 104 (86.7 %, [79.4, 91.6]) | 105 (87.5 %, [80.4, 92.3]) | 103 (85.8 %, [78.5, 91.0]) |
| E2 | Franka | 96 | 90 (93.8 %, [87.0, 97.1]) | 95 (99.0 %, [94.3, 99.8]) | 94 (97.9 %, [92.7, 99.4]) | 94 (97.9 %, [92.7, 99.4]) |
| E2 | Robotiq | 96 | 77 (80.2 %, [71.1, 86.9]) | 76 (79.2 %, [70.0, 86.1]) | 75 (78.1 %, [68.9, 85.2]) | 75 (78.1 %, [68.9, 85.2]) |

### Invalid evaluations, physical non-retention and execution failures

These are counted separately. Execution failures can coincide with the
other two.

| Condition | Gripper | Invalid evaluations (conv / adapt / matched / memory) | Physical non-retention | Execution failures |
|---|---|---|---|---|
| E1 | Franka | 0 / 0 / 1 / 0 | 8 / 0 / 0 / 0 | 8 / 0 / 1 / 0 |
| E1 | Robotiq | 2 / 1 / 0 / 2 | 11 / 15 / 15 / 15 | 0 / 3 / 2 / 7 |
| E2 | Franka | 0 / 1 / 2 / 2 | 6 / 0 / 0 / 0 | 6 / 1 / 2 / 1 |
| E2 | Robotiq | 0 / 0 / 1 / 1 | 19 / 20 / 20 / 20 | 0 / 1 / 2 / 1 |

* **Franka.** Every physical non-retention is a conventional
  `lost_during_load` under `down_10n`:
  * E1: `box_s030_h050_m0300_f050`, `box_s050_h050_m0080_f050`,
    `cyl_s040_h060_m0050_f050` and `cyl_s040_h060_m0250_f050`, at both
    repetitions;
  * E2: `box_s050_h050_m0300_f050` and `cyl_s025_h060_m0050_f050`, at all
    three repetitions.

  Each is followed by a release refusal (fingers past the joint range),
  which is the execution failure and the relaunch. Franka invalid
  evaluations occur in the adaptive arms only (1 in E1, 5 in E2).
* **Robotiq.** The non-retention is concentrated in the small category:
  * E1: `sph_s040_h040_m0100_f080` fails under every policy, plus
    `cyl_s025_h060_m0050_f100` and `cyl_s040_h060_m0050_f100`;
  * E2: `cyl_s025_h060_m0050_f050` (conventional 5/12, adaptive arms
    3/12) and `cyl_s025_h060_m0250_f100` (0–1/12).

  The adaptive arms record more `excessive_displacement` than conventional:
  15 against 10 in E1, and 13–15 against 10 in E2. Every Robotiq execution
  failure in the adaptive arms is a `recovery_required` final state on those
  objects.

## 4. Does memory change the outcome?

**No effect of memory on retention was detected, in either condition or
either gripper.** The decisive observation is how rarely memory_aware ran
anything other than the adaptive controller's own configuration:

| Condition | Gripper | Pairs with identical initial parameters (adaptive vs memory_aware) | Discordant there (adaptive only / memory only) | Pairs with different parameters | Discordant there |
|---|---|---:|---|---:|---|
| E1 | Franka | 112 | 0 / 0 | 8 | 0 / 0 |
| E1 | Robotiq | 118 | 2 / 1 | 2 | 0 / 0 |
| E2 | Franka | 87 | 2 / 1 | 9 | 0 / 0 |
| E2 | Robotiq | 96 | 1 / 0 | 0 | – |

Across both conditions, 413 of 432 pairs (95.6 %) gave the two arms
identical initial parameters. In those pairs memory either fell back or
recommended the baseline values. All 7 discordant pairs between adaptive
and memory_aware lie in that group (5 adaptive only, 2 memory only). They
are run-to-run variation of one controller with one configuration, and
they set the noise floor of this experiment. In the 19 pairs where memory
did change the parameters, the two arms never disagreed: every one of the
19 was retained by both.

Paired retention differences, memory_aware against each other policy
(first minus second, Newcombe 95 %):

| Comparison | E1 Franka | E1 Robotiq | E2 Franka | E2 Robotiq |
|---|---|---|---|---|
| adaptive − memory_aware | 0.0 % [−3.1, 3.1] | +0.8 % [−2.7, 4.5] | +1.0 % [−3.8, 6.3] | +1.0 % [−1.8, 4.1] |
| matched − memory_aware | −0.8 % [−4.6, 2.3] | +1.7 % [−1.3, 5.1] | 0.0 % [−5.4, 5.4] | 0.0 % [−2.2, 2.2] |
| conventional − memory_aware | −6.7 % [−12.6, −2.2] | +3.3 % [−0.2, 7.6] | −4.2 % [−11.1, 2.1] | +2.1 % [−1.3, 5.8] |

Every interval against adaptive and matched includes zero. They are wide
relative to the effect memory could have here, because memory moved the
parameters in only 4.4 % of pairs.

### Where memory improves or worsens the outcome

The full lists, with the memory source and both efforts for every pair,
are in `comparative.md` under "Where memory_aware improves or worsens the
outcome".

* **Against conventional.** All Franka improvements (8 in E1, 6 in E2) are
  `down_10n` losses of the conventional controller at 20 N that every
  adaptive arm retains by escalating to the 30 N hold effort.
  * In E1, 2 of the 8 are memory fallbacks; 2 ran at a memory-changed
    22 N, which adaptive also retained at 20 N.
  * In E2, 3 are fallbacks; 3 ran at a memory-changed 22 N, which
    adaptive also retained.

  The improvement is the adaptive controller's, not memory's.
  memory_aware is worse than conventional in:
  * E1 Robotiq, 4 pairs: 3 on the fallback object `cyl_s025_h060_m0050_f100`
    and 1 at the baseline 2.5 N·m;
  * E2 Robotiq, 2 pairs at the baseline 2.5 N·m;
  * E2 Franka, 2 pairs, both invalid evaluations at the baseline 20 N.
* **Against adaptive and matched.** The only differences are the
  identical-configuration discordances above, plus invalid evaluations of
  one arm or the other.

## 5. Memory recommendations, fallbacks and effort changes

| Condition | Gripper | Recommended (Wilson 95 %) | Fallback | Fallback reasons | Initial effort changed | Origin of the changes |
|---|---|---|---|---|---|---|
| E1 | Franka | 118/120 (98.3 %, [94.1, 99.5]) | 2 | conflicting negative evidence 2 | 8 (−2 N ×4, +2 N ×4) | missing or invalid history trials 8 |
| E1 | Robotiq | 104/120 (86.7 %, [79.4, 91.6]) | 16 | insufficient evidence 16 | 2 (−0.25 N·m ×2) | comparable failure evidence 2 |
| E2 | Franka | 60/96 (62.5 %, [52.5, 71.5]) | 36 | insufficient evidence 24, outside the validated limits 9, conflicting negative evidence 3 | 9 (−2 N ×6, +2 N ×3) | missing or invalid history trials 9 |
| E2 | Robotiq | 48/96 (50.0 %, [40.2, 59.8]) | 48 | insufficient evidence 36, outside the validated limits 12 | 0 | – |

**E1 reproduces the 05F readiness decisions exactly.** That is expected:
the queries are in-sample, and placement is not a similarity attribute.

* Franka changes all `cyl_s040_h060_m0050_f050` (4 tasks × 2 repetitions).
* Franka falls back on `box_s030_h050_m0300_f050` `down_10n`.
* Robotiq changes `tall_s035_h070_m0150_f070` `down_5n` to 2.25 N·m.
* Robotiq falls back on `cyl_s025_h060_m0050_f100` and
  `sph_s040_h040_m0100_f080`.

**Where the effort changes come from.**

* **Franka (17 changes, E1 and E2).** None is backed by failure evidence.
  Each traces to the history of development object
  `cyl_s040_h060_m0050_f050`, in which one or two of the five efforts per
  task are invalid evaluations or were never stored. That moves the medoid
  of the remaining successes off 20 N. For example, under `down_5n` the
  20 N trial is an invalid evaluation, and the medoid of {16, 18, 22, 24}
  is 18 N. The 9 E2 changes are on validation object
  `cyl_s025_h060_m0050_f050`, whose nearest experiences are all from
  `cyl_s040_h060_m0050_f050`: it inherits the same artefact. **These
  changes come from missing and invalid trials, not from genuine
  historical evidence about the effort.**
* **Robotiq (2 changes, E1).** Both are backed by a genuine supervised
  failure: `tall_s035_h070_m0150_f070` `down_5n` failed at 3.0 N·m in the
  history, and the medoid of the four successes (2.0–2.75) is 2.25 N·m.
* **Outcomes.** All 19 changed trials were retained, and so was the
  adaptive arm's trial at the baseline effort in every one of those pairs.

**Out-of-sample behaviour (E2).** Memory recommends much less often for
the validation objects. Three mechanisms account for every fallback:

* **Low similarity.** `cube_40` (best similarity 0.69) and `cylinder_d50`
  (0.64) never pass the 0.75 gate. These are the shared catalogue objects
  that have no friction value, as their v1 counterparts do not.
* **No support.** Robotiq `cyl_s025_h060_m0250_f100` retrieves only
  experiences with no success.
* **Constraint rejection.** `box_s050_h050_m0300_f050` is declared
  `medium` (baseline aperture 0.08 m), consistently with its development
  twin. Its nearest experiences are the heavy *small* boxes, run at 0.06 m.
  The constraint check refuses to carry a different opening aperture
  across, and the decision falls back ("outside the validated limits").
  This is the intended behaviour: no cross-category transfer.

**A recommendation is not a prediction of success.**

* On Robotiq in E2, memory recommended the baseline 2.5 N·m for all 12
  `cyl_s025_h060_m0050_f050` trials, and memory_aware retained 3 of them.
* Retention among recommended trials:
  * Robotiq: 102/104 in E1, 39/48 in E2;
  * Franka: 58/60 in E2.
* Retention among fallback trials:
  * Robotiq: 1/16 in E1, 36/48 in E2;
  * Franka: 36/36 in E2.

These conditional rates are descriptive. They mostly reflect which objects
fell into each group.

## 6. Gripping effort, effort usage and duration

**The adaptive controller removes almost all of memory's effect on the
gripping effort.** It escalates every grasp to its hold effort:

* Franka 30 N: E1 120/120 trials; E2 95/96, the other being a trial that
  ended on invalid observations.
* Robotiq 3.5 N·m: E1 118 of 120 memory_aware trials; E2 every trial.

Memory chooses only the initial (contact) effort, so the final grasp
effort is the same in all three adaptive arms. Paired grasp-effort
differences between them are below 0.1 N and 0.02 N·m, with every interval
containing 0.

| Condition | Gripper | Mean initial effort (conv / adapt / matched / memory) | Mean grasp effort | Mean duration, s |
|---|---|---|---|---|
| E1 | Franka | 20 / 20 / 22 / 20.0 N | 20 / 30.0 / 29.9 / 30.0 N | 2.62 / 3.45 / 3.42 / 3.44 |
| E1 | Robotiq | 2.5 / 2.5 / 2.5 / 2.5 N·m | 2.5 / 3.49 / 3.49 / 3.48 N·m | 2.79 / 2.87 / 2.88 / 2.85 |
| E2 | Franka | 20 / 20 / 22 / 19.9 N | 20 / 29.9 / 29.8 / 29.9 N | 2.61 / 3.43 / 3.43 / 3.42 |
| E2 | Robotiq | 2.5 / 2.5 / 2.5 / 2.5 N·m | 2.5 / 3.5 / 3.5 / 3.5 N·m | 2.79 / 2.91 / 2.88 / 2.89 |

The adaptive arms grip with 50 % more force than conventional on Franka
(30 N against 20 N) and 40 % more on Robotiq (3.5 against 2.5 N·m).
They also take longer:

* Franka: +0.81 to +0.83 s per trial; paired intervals of about ±0.04 s.
* Robotiq: +0.06 to +0.12 s.

Among the three adaptive arms, every paired duration difference is under
0.035 s, and every interval contains 0.

## 7. Adaptive against conventional, by gripper and category

* **Franka.** The adaptive arms retain more, entirely on the low-friction
  and heavy objects under `down_10n`:
  * E1 conventional − adaptive: −6.7 % [−12.6, −2.2], 0 against 8
    discordant, sign test p = 0.008 (descriptive);
  * E2: −5.2 % [−12.0, 0.6], or −6.3 % [−13.1, −1.2] over valid pairs.

  Every object in the large category and most in the small category are
  retained by every policy.
* **Robotiq.** No advantage for the adaptive arms. Conventional retains
  slightly more in both conditions: E1 +2.5 % [−1.5, 7.0] against
  adaptive, E2 +1.0 % [−3.0, 5.3]. The intervals include 0. The difference
  sits in the small category, where the adaptive arms' escalation to
  3.5 N·m coincides with more `excessive_displacement`. The medium and
  large categories are retained by every policy in both conditions.

These findings concern the adaptive controller frozen in 04B. They are
reported because the brief asks for all four policies; they are not memory
effects.

## 8. Matched comparator: sensitivity of its historical selection

The comparator chose its effort once, before the first trial, as the
highest supervised-success share over all history trials. Invalid
evaluations sit in the denominator, and ties go to the effort closest to
the baseline, then the lower one. The table recomputes that choice under
other treatments of invalid and missing trials. **It is descriptive only.
The comparator is unchanged, and nothing was rerun with another value.**

| Gripper | Rule | Shares at 16 / 18 / 20 / 22 / 24 N (Franka), 2.0–3.0 N·m (Robotiq) | Choice |
|---|---|---|---|
| Franka | as frozen: successes / stored trials | 98.3 / 96.6 / 96.6 / 100 / 100 % | **22 N** |
| Franka | invalid excluded: successes / valid trials | 98.3 / 98.3 / 100 / 100 / 100 % | 20 N |
| Franka | all planned: successes / planned trials | 98.3 / 95.0 / 95.0 / 98.3 / 96.7 % | 22 N |
| Robotiq | as frozen | 86.7 / 86.7 / 86.7 / 86.7 / 85.0 % | **2.5 N·m** |
| Robotiq | invalid excluded | 86.7 / 88.1 / 92.9 / 88.1 / 85.0 % | 2.5 N·m |
| Robotiq | all planned | 86.7 / 86.7 / 86.7 / 86.7 / 85.0 % | 2.5 N·m |

The script reproduces the frozen shares exactly for both grippers.

* **Franka: 22 N rests on invalid evaluations.** In the history, 20 N had
  57 successes, no failure, 2 invalid evaluations and 1 unstored trial.
  22 N had 59 successes and 1 unstored trial. The only supervised failures
  in the whole history are at 16 N and 18 N (one each). Excluding invalid
  evaluations would have made 20 N, the baseline, the choice, and the
  comparator would then have equalled the adaptive arm. It made no
  difference to the outcome: adaptive against matched is +0.8 %
  [−2.3, 4.6] in E1 and +1.0 % [−3.8, 6.3] in E2.
* **Robotiq: stable.** The choice is the baseline under every rule, so the
  comparator arm ran exactly the adaptive configuration. Excluding invalid
  evaluations widens the baseline's lead, since 4 of its 8 non-successes
  are invalid.

## 9. Conclusions

1. **The memory-aware controller is indistinguishable from the adaptive
   controller and from the matched comparator.** This holds in-sample (E1)
   and on the validation objects (E2), for both grippers. Its paired
   retention difference against each is within ±1.7 %, and every interval
   includes zero.
2. **This is mostly because memory rarely changes anything.** Memory moved
   the initial effort in 19 of 432 pairs (4.4 %). The adaptive controller
   escalates every grasp to the same hold effort, so even those changes
   leave the final grip unchanged.
3. **17 of the 19 changes are artefacts of the history, not evidence.**
   All Franka changes come from invalid or unstored trials in the
   development history of one object, and E2 propagates them to a similar
   validation object. Only the two Robotiq changes rest on a genuine
   supervised failure.
4. **The safeguards behave as designed out of sample.** In E2 memory falls
   back for 38 % (Franka) and 50 % (Robotiq) of the validation trials,
   through three mechanisms:
   * low similarity on objects with undeclared friction;
   * no supporting success;
   * a refused cross-category transfer of the opening aperture.
5. **The comparator's 22 N on Franka is an invalid-evaluation artefact.**
   It did not change any outcome.
6. **Negative findings, preserved.**
   * memory_aware improves nothing measurable over adaptive;
   * memory recommendations are not predictive of success on unseen
     objects (Robotiq `cyl_s025_h060_m0050_f050`, 3/12 retained under a
     recommendation);
   * on Robotiq the adaptive family is not better than the conventional
     controller.

## 10. Limitations

* **Simulation only.** Retention is criterion v2 in MuJoCo. The histories
  are simulation-supervised. On hardware, every application outcome here
  would be `unknown`.
* **Small counts and no confirmatory test.** One discordant pair changes a
  rate by about 1 %. The intervals are descriptive, and there is no
  correction for the six comparisons per gripper and condition.
* **Not independent trials.** E1 repeats the history's own tasks (r1, r2
  against the history's r0). E2's 96 pairs are 8 objects × 4 loads ×
  3 repetitions. Repetitions of a task are not independent, so the
  intervals are optimistic.
* **The design limits memory.** The adaptive controller's escalation to a
  fixed hold effort limits what memory can change. The effort band
  (±20 %) and the selection thresholds were not varied, as the brief
  requires.
* **Run-to-run variation is not zero.** Identical configurations disagree
  in about 1–3 % of pairs. Any memory effect smaller than that cannot be
  seen here.
* **Shared objects lack friction.** `cube_40` and `cylinder_d50` have no
  friction value in either version of the task inputs, which lowers their
  similarity. No property was invented to compensate.

## 11. CI

* **Before starting.** Run 49496653442 on `9c59d8e` passed both jobs.
* **On this branch:**

| Commit | Run | Result | Cause |
|---|---|---|---|
| `9c59d8e` | 49507092120 | launch tests failed | `test_speed_response_ros`: no goal result. Gateway reported "gripper not ready: no recent answer from controller_manager" and slow steps up to 1.5 s. Known slow-host launch timing (05F class). The same commit passed in 49496653442. |
| `249bd36` | 49508050848 | tests failed | `test_the_database_holds_no_evaluator_or_scenario_information`: leak token `f050` found **inside a SHA-256 digest** (`…934f050e63…`) of a timestamped record. Not a leak and not a timing issue: a fragile substring test that fails when a random digest contains a 4-hex-character token. Not fixed here (outside 06A scope); proposed as a separate task. |
| `a9cc87d`, `03a097c`, `ce74e26` | 49509469332, 49509708279, 49516674838 | passed | |
| `dda8297` | 49516951879 | launch tests failed | `test_cancellation_recovery_ros` (aborted instead of cancelled), `test_session_lifecycle_ros`, `test_adaptive_grasping_ros`, each amid "gripper not ready" (controller status unknown, joint states stale). The commit touches only `comparative.py` and a root-level test, no ROS code; `6edcae1`, with identical code, passed both jobs. Slow-host launch timing. |
| `6edcae1`, `b8f40af` | 49517023767, 49523039452 | passed | |

No functional regression was found.

## 12. Reproduction

Environment (as for every ROS run in this repository):

```bash
source .venv/bin/activate && source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src && source install/setup.bash
for g in franka_hand robotiq_2f85; do
  gunzip -kf results/experience_collection/sim_supervised_v1/$g/experience.sqlite.gz
  chmod 444 results/experience_collection/sim_supervised_v1/$g/experience.sqlite
done
```

E1 ran from a detached worktree at `9c59d8e` (code trees identical to the
frozen E1 manifest); E2 from a detached worktree at `03a097c` (identical to
the E2 manifest). Each gripper ran in its own process with its own
`ROS_DOMAIN_ID`, both grippers in parallel.

```bash
# E1 (at 9c59d8e), per gripper g in franka_hand, robotiq_2f85
python benchmarks/memory_aware_experiment/experiment.py run --condition E1 --gripper $g \
  --history $g=results/experience_collection/sim_supervised_v1/$g/experience.sqlite \
  --output results/memory_aware_experiment/E1 \
  --approval results/memory_aware_experiment/approval_06A_E1.yaml \
  --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml \
  --manifest results/memory_aware_experiment/frozen/experiment_manifest.json

# E2 (at 03a097c), per gripper g
python benchmarks/memory_aware_experiment/experiment.py run --condition E2 --gripper $g \
  --history $g=results/experience_collection/sim_supervised_v1/$g/experience.sqlite \
  --output results/memory_aware_experiment/E2 \
  --approval results/memory_aware_experiment/approval_06A_E2.yaml \
  --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml \
  --task-inputs benchmarks/experience_collection/task_inputs_v2.yaml \
  --manifest results/memory_aware_experiment/frozen_E2/experiment_manifest.json
```

Analysis (offline; reads the committed results, runs nothing):

```bash
H=results/experience_collection/sim_supervised_v1
for c in E1 E2; do
  python benchmarks/memory_aware_experiment/comparative.py results/memory_aware_experiment/$c/$c \
    --labelling franka_hand=$H/franka_hand/labelling.jsonl \
    --labelling robotiq_2f85=$H/robotiq_2f85/labelling.jsonl \
    --output results/memory_aware_experiment/$c/comparative.json \
    --markdown results/memory_aware_experiment/$c/comparative.md
done
```

The analysis reads `application.jsonl[.gz]`, `evaluation_v2.jsonl`,
`load.jsonl` and `memory_decisions.jsonl[.gz]` and accepts the gzipped
forms committed here.

## 13. For review

E1 and E2 are complete; work stops here for review. Nothing further was
run. Decisions for the project owner:

* Whether the history's invalid and unstored trials should be handled
  differently before any further memory experiment. Today they shift the
  medoid (memory) and the comparator's share. Any such change would need
  a new history version and new manifests; nothing was changed here.
* Whether the leakage test's substring match should be made digest-safe
  (proposed as a separate task).

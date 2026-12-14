# Outcome confirmation and experimental readiness (assignment 05B): results

Branch `engineering/outcome-confirmation-and-experimental-readiness`, based on
the 05A head `fbf11a6`. Nothing was merged into `main`, and the research
branch was not changed.

**Status: ready for review. Nothing was approved or run beyond the
development checks.**
- No confirmation source is authorised for production memory.
- The operator pilot awaits annotation.
- The full experience history was not collected.
- No comparative experiment (E1, E2) was run.
- No claim about grasping performance is made.

## 1. Commits

| Task | Commit | Content |
|---|---|---|
| C01 | `e6a803e` | sensing requirements for outcome confirmation |
| C02 | `c13a5f3` | optical retention sensing investigation |
| C03 | `88ff1a8` | load-based outcome sensing investigation |
| C04 | `03864c6` | recommendation: two bench laser displacement beams |
| C05 | `1f0e1e9` | independent sensor observation interface |
| C06 | `01ba063` | experimental bench laser prototype (off by default) |
| C07 | `e63db5f` | independent retention criterion `bench-laser-retention/1` |
| C08 | `d296317` | bounded development-only validation of the criterion |
| C09 | `5c5fa7b` | operator-confirmation pilot, awaiting annotation |
| C10 | `0cafd20` | collection grid, `experience-collection-config/1` 1.0.0, declared |
| C11 | `b85d492` | collection runner and independent confirmation ingestion |
| C12 | `c996aca` | history freeze: manifest, read-only view, verification |
| C13 | `4cbab04` | memory selection 1.0.0, provisionally frozen |
| C14 | `b753677` | memory-aware policy in the adaptive grasping benchmark |
| C15 | `1d83e10` | matched fixed-effort comparator |
| C16 | `956c1f2` | paired, isolated experiment runner and pairing plans |
| C17 | `660b4f8` | experiment analysis |
| C18 | `fd36ce2` | root cause of the intermittent CI launch-test failures |
| C19 | `b33e50c` | fixes: two launch tests measure what they name |
| C20 | `3fea9e7` | regression: starved and repeated runs, CI step |
| C21 | `bd2f3be` | pipeline validation on development trials, plus a defect fix |
| C22 | `9d865be` | full regression and CI: declare Pillow, which CI found undeclared |
| C22 | `75b2ace` | full regression and CI: drop the PIL type ignore that typed Pillow made unused |
| C22 | `ff12ea0` | full regression and CI: regenerate the memory demo results for selection 1.0.0 |
| C23 | this commit | this document and the protocol update |

**Combined, additional and skipped tasks**

- Combined:
  - C21 includes the fix of a defect its check found: memory decisions
    were not linked to their executions in the evaluation database.
  - C22 is three commits, each a fix of what the full regression found:
    the undeclared Pillow dependency, the type ignore that the typed
    Pillow then made unused, and the memory demo results that C13's
    version change had made stale. CI's lint job, failing since C09,
    had hidden the last one. The regression results are in section 11.
- Additional: the two further C22 fixes, so the branch has 25 commits
  for the 23 tasks, rather than splitting or merging fixes artificially.
- Skipped: none.
- Order: C09 was committed after C10 because the pilot reused C10's grid
  efforts.

## 2. Sensing approaches (C01 to C04)

The full study is in `outcome-sensing-investigation.md`, sections 1 to 4.

**Requirements (C01).**
- Establish retention within the 5 mm task tolerance, from support removal
  to the end of the post-load period.
- Do so independently of the policy and of the evaluator.
- Report an explicit unknown when the evidence is insufficient.

**Optical (C02).**
- A fixed presence light barrier gives only one bit.
- A single-point laser displacement sensor measures a surface's distance
  along its beam, with micrometre-level repeatability.
- Camera tracking would need a perception pipeline, which is out of scope.
- A geometry study placed two beams per gripper.

**Load (C03).**
- Candidates: a gripper-mount force/torque sensor, a support load cell, a
  catch-tray load cell, and object weighing.
- Load sensing can establish presence and loss.
- It cannot establish displacement within 5 mm.

**Comparison (C04).** The optical option measures displacement along two
axes. The load option is better for corroborating losses.

## 3. Recommended mechanism (C04 to C07)

The minimum viable configuration is experimental and not approved:

1. Two single-point laser displacement beams per gripper bench:
   - bottom: upward, 20 mm above the floor;
   - side: horizontal at grasp height along the free axis, 100 mm
     standoff.
2. An explicit sensor model, `laser-displacement-model/1`, with
   calibration `bench-laser-calibration/1`:
   - measuring range 50–150 mm;
   - noise 0.05 mm, quantisation 0.01 mm, linearity ±0.1 mm;
   - 0.5 % dropouts;
   - 100 Hz, 5 ms latency;
   - stated uncertainty 0.076 mm.
3. A task-level monitor with the criterion `bench-laser-retention/1`:
   - tolerance 5 mm, guard band 3 u;
   - failure needs 2 consecutive samples;
   - maximum gap 0.1 s;
   - a reference at rest.
   It outputs success, failure or unknown, and would issue
   `outcome-confirmation/1` `task_level` confirmations.
4. No load sensor, camera, tactile array, arm or placement infrastructure.

**Isolation.**
- The prototype starts only with `experimental_sensing:=true`.
- The default launch and scene are byte-identical to before.
- Only the sensor model reads the raw rays.
- Its confirmations reach a store only under a policy that names the
  source, and no policy does.

## 4. Sensor accuracy and limitations (C08)

The C08 validation covers development scenarios only, with criterion
parameters declared before either subset ran:

| subset | trials | true success | true failure | false success | false failure | unknown |
|---|---|---|---|---|---|---|
| criterion_development | 58 | 52 | 0 | 0 | 0 | 2 (harness, fixed) |
| criterion_validation | 66 | 55 | 7 | 0 | 0 | 0 |

- No disagreement with a valid criterion v2 label occurred.
- Empty closures and invalid placements gave unknown.
- Removing a beam or cutting the stream never produced a success.
- 4 trials that v2 marks non-physical (`invalid_evaluation`) were bench
  failures. The bench cannot tell a simulator artefact from a real loss.
- Latency:
  - delivery: median 21–22 ms, maximum 104 ms;
  - failure verdict: 0–0.11 s after support removal;
  - success verdict: only at the end of the trial.

**Limitations.**
- The validation is small: 9 valid failures, 4 of them one Robotiq
  sphere. (Corrected in 05C: 7 reference-valid failures; the 9 were bench
  failure verdicts, 2 on invalid evaluations. See
  `outcome-sensing-investigation.md`, section 9.) There was no `lost_during_load` case and no Franka grasp loss.
- The false-success rate is therefore only weakly bounded.
- The closing axis and rotation are not measured.
- Agreement with v2 is consistency with a simulator-side reference, not
  physical accuracy.
- Every sensor number is an assumption for the sensor class.

## 5. Operator pilot (C09): awaiting annotation

- **No human annotation exists, and none was simulated.**
- The package (`results/outcome_sensing/operator_pilot/package/`) holds
  16 shuffled development trials:
  - videos and contact sheets;
  - instructions with the criterion `operator_visual_retention`;
  - a blank form, which ingestion refuses.
- The mapping to trials, the bench verdicts and the v2 labels are sealed.
- The sealed labels contain 13 retained, 1 excessive displacement and
  2 invalid evaluations. The pilot can therefore measure agreement on
  successes and the unknown rate, not failure detection.
- The manifest names `d296317`, but the recording ran from a working tree
  that also held the pilot harness. See the provenance note in the
  investigation, section 8.

## 6. Collection readiness (C10 to C12, C21)

**Grid.** `config/experience_collection.yaml` 1.0.0 is declared, not
approved.
- It runs the frozen adaptive controller 1.0.0, changing only the initial
  effort:
  - Franka: 16, 18, 20, 22, 24 N;
  - Robotiq: 2.0, 2.25, 2.5, 2.75, 3.0 N*m.
- Scenarios: scenario set v2, development split, repetition 0.
- Order: seeded with 2026.
- Size: 300 trials per gripper, 600 in all.

**Runner (`collect.py`).**
- It refuses the full collection unless the configuration is approved.
- It writes one database per gripper.
- Evaluator records go to a separate file.
- Bench candidates are written only to a file.

**Ingestion.**
- Separate from the runner.
- It requires a policy file naming the authorised sources (none by
  default).
- It refuses synthetic confirmations and frozen histories.
- It records every receipt.

**Freeze.**
- The freeze writes a manifest: hash, configuration, revision, per-effort
  counts and confirmation arrivals.
- The database becomes read-only.
- Readers get a verified, read-only view.

**Pipeline check (C21).**
- Four real development trials per gripper ran through collection,
  ingestion and freeze.
- All bench candidates were refused as unauthorised.
- Each history was frozen with 4 unknown experiences.
- Data: `results/experience_collection/pipeline_check/` (not evidence).

**Readiness.** Collection is mechanically ready. It produces no usable
history until a confirmation source is approved: every trial stays
unknown, and memory falls back.

## 7. Memory configuration

| file | version | status | SHA-256 |
|---|---|---|---|
| `config/memory_selection.yaml` | 1.0.0 | provisionally frozen pending final experiment approval | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |

- The values are identical to 0.5.0, with no tuning.
- `adaptive_controllers.yaml` 1.0.0
  (`fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9`)
  and conventional profiles 0.3.0 are unchanged.

## 8. Benchmark and comparator readiness (C14 to C17, C21)

**Benchmark (C14).**
- Policies: `conventional`, `adaptive`, `adaptive_matched_fixed` and
  `memory_aware`.
- A reading policy opens only a verified frozen history of its own gripper.
- The benchmark refuses:
  - cross-gripper use;
  - writing to the history;
  - a history given to a policy that reads none.
- Decisions are logged per run.

**Matched comparator (C15).**
- `adaptive-matched-fixed-comparator/1` chooses once, from the frozen
  history.
- Rule: the highest confirmed-success share, with unknown in the
  denominator. Ties go to the value closest to the baseline, then the
  lower one.

**Experiment runner (C16).**
- Each policy runs in its own launch.
- The policy order is fixed.
- Pairs are keyed by (condition, gripper, scenario).
- The matched choice and the history hash are checked after every group.
- It refuses to run E1 or E2 without an approval file. `--pipeline-check`
  runs at most 4 trials.

| plan | launch groups | pairs |
|---|---|---|
| E1 | 30 | 240 |
| E2 | 16 | 192 |

**Analysis (C17).**
- Wilson 95% intervals.
- Denominators are the planned pairs.
- Incomplete pairs are listed.
- Results conditional on memory activation are reported separately.
- A descriptive sign test.

**Pipeline check (C21).** Two trials per gripper, four policies:
- all pairs complete;
- the history was unchanged;
- the matched choice was the baseline;
- the memory-aware policy fell back on every trial for insufficient
  evidence;
- the analysis ran.

It found one defect, fixed in C21: decisions were logged only to JSONL,
so the execution link in the evaluation database failed. Data:
`results/memory_aware_experiment/pipeline_check/` (not evidence).

**Readiness.** The benchmark, comparator, pairing and analysis work end to
end on real trials. A comparison is blocked by the confirmation source and
by approval.

## 9. CI investigation and fixes (C18 to C20)

See `ci-launch-test-root-cause.md`.

**Overlap is not the cause.** Failures occur in both jobs, on separate
VMs, with ctest serial and packages not overlapping.

**Cause.**
- On a CPU-starved host the simulator keeps to real time, but its services
  answer late.
- The gateway's `set_parameters` call to the simulator took 0.10–0.44 s.
  The gateway makes it for each adjustment and before each `force_pid`
  trajectory.
- One core shared with three busy loops reproduced the adjustment-test
  failure.
- In every classified CI failure of `test_controller_lost_during_execution`,
  the controller was deactivated before the trajectory arrived.

**Fixes.** No limit was raised and no assertion removed.
- The gateway reports the parameter call's duration
  (`AdjustEffort.actuation_latency`).
- The adjustment test applies its unchanged limit to the rest of the round
  trip, and the deadline to the whole.
- The controller-loss test deactivates the controller once the fingers
  move.
- The gateway logs slow steps.

**Regression.**
- Starved: 4/4 and 2/2 runs passed. Before the fix, 2 of 3 failed.
- The whole launch suite passed twice on idle cores (24 tests, 2963
  cases, 0 failures).
- A CI step runs both tests under starvation.

**Not fixed, and reported.** Intermittent failures of
`test_grasp_cycle_ros`, `test_session_lifecycle_ros`,
`test_adaptive_grasping_ros` (Robotiq), `test_hold_ros` and others share
the pattern but were not reproduced. See the root-cause document,
section 5.

## 10. Research constraints

- Memory holds no evaluator labels.
- No application reads hidden simulator ground truth: the bench sees rays
  through a sensor model, and the evaluator runs offline.
- No sensor observation or operator confirmation was fabricated. Pilot
  annotations: none.
- No future information is used: decisions are as-of, and the history is
  frozen before evaluation.
- No cross-gripper transfer.
- No parameter optimisation: memory 1.0.0 equals 0.5.0, and the criterion
  was declared before validation.
- No camera or tactile perception pipeline. The operator camera is for
  people only.
- No arm and no placement infrastructure.
- Frozen controller profiles are unchanged.
- Reserved scenarios were not run.
- No full collection, and no E1 or E2 run.
- No claim of improved grasping.

## 11. Tests and CI

**Local, at `ff12ea0`**

- `scripts/check.sh` (ruff, mypy over 312 files, repository tests):
  exit 0, 77 repository tests passed.
- `colcon test` of grasping_simulation and grasping_control, unit tests:
  - grasping_simulation 44/44 passed;
  - grasping_control: test_memory_demo failed on the first run, because
    the committed demo still recorded memory selection 0.5.0. Fixed in
    `ff12ea0`; the re-run passes, and colcon test-result then reports
    2231 tests, 0 failures, 7 skipped.
- Launch suite, `until-fail:2` on idle cores: 24 tests per pass, 2963
  cases, 0 failures (section 9).
- Starved CPU (1 core, 3 busy loops) after the fixes:
  test_adjustment_under_load_ros 4/4, test_cancellation_recovery_ros 2/2
  (2 of 3 adjustment runs failed before the fix).

**GitHub CI, run 49327180903 at `ff12ea0`: success**

- "Lint, type check and tests": success. `scripts/check.sh --ros`:
  119/119 CTest tests passed; 3163 test cases, 0 failures, 8 skipped.
- "Gripper control launch tests, repeated": success.
  - Three repeated passes of the launch tests: 149 cases, 0 failures,
    7 skipped.
  - Starved step (1 busy loop on one core):
    test_adjustment_under_load_ros 2/2, test_cancellation_recovery_ros
    2/2.

**Earlier CI on this branch**

- The lint job failed from C09 to `9d865be`, first on the undeclared
  Pillow import and then on the unused type ignore. While it failed, it
  hid the stale memory demo.
- The repeated job succeeded on `fd36ce2`, before the fixes. The failure
  was intermittent, which is why C20 adds the starved step to CI.

## 12. Blockers

1. **No approved confirmation source (research blocker).**
   - The bench laser mechanism is validated only on development trials,
     and only lightly on failures.
   - The operator source has no annotations.
   - Until one is approved, every history trial stays unknown, and the
     memory-aware policy is the adaptive controller.
2. **The operator pilot awaits annotation.** It needs a person, and it
   cannot test failure detection with one valid failure.
3. **The full collection (600 trials) is not approved.**
4. **E1 and E2 are not approved.**
5. **Residual CI flakiness.** Untreated timing-sensitive launch tests can
   still fail on starved runners (section 9).

## 13. Decisions needed before 05C

1. Whether to authorise the bench laser monitor
   (`task:bench_laser_monitor`, `bench-laser-retention/1`) as a
   confirmation source for production memory. If it is authorised:
   - on what validation, given 9 valid failures (7, corrected in 05C);
   - with what policy entry.
2. Whether to run the operator pilot with a named annotator, and whether
   to extend it with more failure trials.
3. Approval of the collection grid (C10) and of running the full 600-trial
   collection with the approved source.
4. Final approval of memory selection 1.0.0, now provisionally frozen.
5. Approval to run E1 and then E2, under the protocol.
6. Merging this branch, 05A and 05B, into `main`.
7. Whether to treat the remaining timing-sensitive launch tests (section
   9) as a separate task.

# Sensor validation, integration and experience collection (assignment 05C): results

Branch `engineering/experience-collection-and-validation`, created from
`main` at the integration merge `972e74e`. Nothing from 05C was merged into
`main`, and the research branch was not changed.

**Status: stopped at the sensor authorisation gate. Ready for review.**
- The bench laser monitor **failed** its declared authorisation gates (G2
  and G5). It is **not authorised** as a confirmation source.
- Therefore, as the brief requires:
  - the authorisation policy (C09, C10) was not implemented;
  - the collection pilot and the 600-trial collection (C12, C13) were not run;
  - there is no history to analyse, assess or freeze (C14 to C16).
- The operator pilot is extended to 32 trials and **awaits annotation**.
  No annotation was made or simulated.
- No comparative experiment (E1, E2) was run. No claim about grasping
  performance or physical sensor accuracy is made.

## 1. Integration (WP-A, task 01)

- **PR:** [aditya89bh/memory-aware-grasping#6](https://github.com/aditya89bh/memory-aware-grasping/pull/6)
  merged the 05A and 05B branch (head `a896d52`) into `main`.
- **Merge:** a standard merge commit, `972e74e`, with parents `66114ba` and
  `a896d52`, no squash or rebase. It keeps all 56 commits. Its tree is
  identical to the branch head's.
- **Checks before the merge:**
  - `main` was an ancestor of the branch: 56 commits ahead, 0 behind, no
    conflicts;
  - CI succeeded on `a896d52` (run 49334475240);
  - the frozen configurations were unchanged;
  - DB schema 2 to 5 and `grasp-experience/1` to `/2`, with migration tests
    passing;
  - ROS interfaces: `SensorObservation.msg` added, and a trailing field
    added to `AdjustEffort.srv`.
- **The merge preceded its own PR check.** The PR's own `pull_request` run
  (49369409545) was still in progress when the PR was merged. The
  justification was the identical tree and the success on the head commit.
  That run then succeeded on both jobs.
- **CI on `main` after the merge (run 49372891475, `972e74e`): success.**
  Both jobs passed: "Lint, type check and tests" and "Gripper control
  launch tests, repeated".

## 2. Commits

| Task | Commit | Content |
|---|---|---|
| 01 | `972e74e` (on `main`, PR #6) | integration merge of 05A and 05B; this branch starts here |
| C02 | `5db8a3e` | reconciliation of the C08 counts (7 valid failures, not 9) |
| C03 | `826c9c0` | targeted failure validation protocol, design pilot, analysis and gates declared before the run |
| C04 | `8c0bcbe` | targeted validation run: 315 trials, raw records |
| C05 | `e325c65` | analysis and physical explanation of the disagreements |
| C06 | `d18b044` | authorisation assessment: not authorised |
| C07 | `b1ff0f6` | operator pilot extension design (P17 to P32) |
| C08 | `e9aa2c8` | operator package blindness audit and annotation form checks |
| C07 | `775fef1` | operator pilot extension recordings, awaiting annotation |
| C09, C10 | none | not implemented: no source is authorised (section 5) |
| C11 | `2c16ad2` | collection configuration verified against the approval; hashes |
| C12, C13 | none | not run: no authorised source |
| C14 to C16 | none | no history exists |
| C17 | `6e1daba` | fix found by the regression: ROS-dependent 05C tests moved to the package suite |
| C18 | this commit | this document |

- **Order.** C07 is two commits: the harness first, then its recordings
  after the validation run, so that two simulations never shared the
  machine. C08's audit came between them, so it also checked the
  recorded package.
- **Additional.** C17's fix commit. The three 05C tests that import the
  ROS packages ran in the repository suite, before the workspace was
  built. CI's lint job therefore failed from `826c9c0` to `775fef1`.
- **Skipped.** C09, C10 and C12 to C16, by the brief's own conditions.

## 3. C08 reconciliation (C02)

The 05B documents gave "9 valid failures" for the C08 validation. In fact
9 was the number of bench *failure verdicts*, and 2 of those were on
invalid evaluations. The reconciled counts:
- 124 trials, of which 120 are grasp trials and 4 empty closures (the
  same 4 as the "invalid placements");
- 109 valid successes and **7** valid failures;
- 4 invalid evaluations and 6 bench unknowns;
- TP 107, TN 7, FP 0, FN 0.

The historical measurements are unchanged.
`reconcile_validation.py` reproduces the counts (`reconciliation.json`).
The 05B documents carry correction notes.

## 4. Sensor validation (C03 to C05)

**Protocol (`bench-laser-failure-validation/1`, `826c9c0`).** Declared and
committed before any validation trial ran:
- the perturbations;
- a lasers-off design pilot, 90 trials, which fixed their magnitudes;
- the cases, the fault injections and the beam-path check;
- the counting rules, the gates, and the analysis code.

There are five natural failure modes, as physically plausible loads on
the held object:
- a downward pull;
- a push along the free axis;
- a push along the closing axis;
- a tilting torque;
- a yaw torque.

Each gripper uses two magnitudes per mode, from the design pilot. They
cover:
- loss during loading;
- excessive vertical and horizontal displacement;
- closing-axis motion;
- rotation.

Fault injection is kept separate from natural failures:
- **empty closures**;
- **beam occluders**: a plate in its own launch;
- **offline observation faults**, eleven kinds: missing beams, cuts,
  outages, delayed delivery, wrong or missing calibration, simulated
  occlusion.

The monitor receives only bench topics and task events. The evaluator's
files are written apart, in `offline/`. Scope: 15 development objects
per gripper, repetition 0, simulation only.

**Run (C04).** 315 trials from `826c9c0` in 95 launches, exit 0:
- 285 perturbed grasps;
- 6 empty closures;
- 24 occluder runs.

**Results (C05; `analysis.json`; investigation doc section 11).** Natural
trials with a valid reference:

| | bench success | bench failure | bench unknown |
|---|---|---|---|
| reference success | 136 | 4 | 0 |
| reference failure | **4** | 135 | 0 |

| rate (exact 95 % interval) | all | Franka | Robotiq |
|---|---|---|---|
| false success | 4/139 = 2.9 % (0.8 to 7.2 %) | 4/84 = 4.8 % (1.3 to 11.7 %) | 0/55 (0 to 6.5 %) |
| false failure | 4/140 = 2.9 % (0.8 to 7.2 %) | 4/47 = 8.5 % (2.4 to 20.4 %) | 0/93 (0 to 3.9 %) |
| successes confirmed | 136/140 = 97.1 % (92.8 to 99.2 %) | 43/47 | 93/93 |
| unknown on valid references | 0/279 (0 to 1.3 %) | 0/131 | 0/148 |

By failure mode, every miss is Franka:
- **closing-axis 40 N push**: 4 false successes;
- **0.25 N m tilt**: 4 false failures;
- **down, free-axis and yaw**: no errors on either gripper.

By v2 class:
- `lost_during_load`: 98/98 detected;
- `lost_during_grasp`: 7/7;
- `excessive_displacement`: 30/34.

Invalid evaluations and empty closures, kept separate:
- the 6 `invalid_evaluation` trials (non-physical simulation) gave bench
  failure;
- the 6 empty closures gave bench **unknown**.

**Physical explanations.**
- **False successes.** On four Franka objects, a 40 N closing-axis push
  slid the object 10 to 21 mm along the closing axis without dropping it.
  - The bottom beam reads vertical distance.
  - The side beam looks along the free axis. A cylinder moving across it
    changes its range by only r - sqrt(r^2 - d^2), at most 4 mm here; a
    box face does not change it at all.
  - **Motion along the closing axis is unobservable with this beam
    layout.** This is a geometric blind spot, not noise.
- **False failures.** A 0.25 N m tilt rotated four Franka objects in the
  grasp.
  - The off-axis bottom beam read 9 to 16 mm.
  - Criterion v2 measures only the translation of the centre, at most
    4.3 mm, so it labels these retained.
  - This error is conservative.

**Faults.**
- No offline fault produced a success or a false success. Missing,
  delayed, cut or uncalibrated data turned successes into unknown.
- Every occluder run failed the beam-path check. The check passed every
  natural grasp, with residuals of at most 0.17 mm.

**Latency and gaps.**
- Failure decision after support removal: median 0.094 s, maximum 1.20 s.
- Failure onset relative to the evaluator's: median +0.010 s, range -0.040
  to +0.312 s.
- Delivery delay: up to 0.188 s.
- Gaps between valid samples: at most 0.040 s in every success. Longer
  gaps occur only after a drop.

**Unobservable conditions.**
- Closing-axis translation.
- Rotation that leaves the centre in place: reported as failure.
- A pure yaw of a round object.
- An empty hand: unknown.
- A static obstruction: only the beam-path check refuses it.

## 5. Authorisation decision (C06)

| gate | result | |
|---|---|---|
| G1 failures | pass | 100 counted (cap 4 per object): Franka 60, Robotiq 40 |
| G2 false success | **fail** | 4/139, all of them Franka |
| G3 invalid and missing data | pass | faults: no success; occluders refused; empty closures unknown |
| G4 successes | pass | pooled with C08: 243/249 = 97.6 % (94.8 to 99.1 %) |
| G5 systematic | **fail** | an unresolved unsafe cluster: Franka `closing_40n` (4 trials) |
| G6 leakage | pass | no evaluator field in the bench records; files kept apart |

**`task:bench_laser_monitor` / `bench-laser-retention/1` is not
authorised, for any gripper or scenario.**
- No threshold, tolerance, beam or gate was changed after the results.
- Nothing was tuned against the validation data.
- A narrower scope (Robotiq only) is not authorised either:
  - it has 40 counted failures, below G1's 60;
  - it has the same blind spot;
  - choosing the scope after seeing the results would be tuning.

## 6. Operator pilot (C07, C08)

The 16-trial 05B package is extended with P17 to P32:
- 8 per gripper, on 8 different development objects;
- two trials per designed category: retention, drop, displacement and
  ambiguous;
- loads taken from the perturbations the validation declared, never from
  a trial's own result.

Designed categories, trial ids, objects, efforts and all evaluator and
bench results are sealed. `operator_pilot.py audit` verifies blindness:
- only the expected files, with matching checksums;
- whitelisted manifest fields;
- no sealed value in any file;
- a blank template;
- status *awaiting annotation*.

The 32-trial package passes. **No annotator was available. No annotation
was made or simulated, and no operator confirmation exists.** The
annotation form (`annotations_template.csv`), the instructions and the
ingestion are ready. The agreement with the evaluator is computed only
after a completed file is submitted.

## 7. Collection pilot (C12)

**Not run.** The pilot needs an authorised confirmation source, and none
exists.

## 8. Full collection (C13)

**Not run.** There is no authorised source. The configuration's status
stays `declared`, so the runner refuses the full collection.

The verified plan (C11, `config_verification.json`):
- 600 trials: 300 per gripper, 60 development scenarios × 5 efforts;
- repetition 0, seed 2026.

Approved values, matched by the files:
- Franka: 16, 18, 20, 22, 24 N;
- Robotiq: 2.0, 2.25, 2.5, 2.75, 3.0 N m;
- memory selection 1.0.0, unchanged: similarity 0.75, coverage 0.70,
  3 confirmed successes, k = 5, initial-effort band ±20 %;
- only the initial effort varies from the frozen adaptive controller
  1.0.0.

| file | SHA-256 |
|---|---|
| `experience_collection.yaml` | `802e5dc09d9d7dc304cac005ea122283067d392a579e7b18ae3bed0da60f2677` |
| `adaptive_controllers.yaml` | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| `memory_selection.yaml` | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| `experimental_scenarios_v2.yaml` | `da5ca32f54264e1b6a7f32b19bbc407fdbaff16c84fb20ccc658d4bc6bb3237b` |
| `task_inputs_v1.yaml` | `8629d5a831b2d61c3b29aad244f68bd5849fe0a9dd7424b0fcca0cede7f9598d` |

## 9. History quality (C14)

**Not done.** No history was collected.

## 10. Memory activation readiness (C15)

**Not assessable.** With no history, there are no eligible experiences.
Every query would fall back to the frozen adaptive controller. Nothing
about selection, diversity or fallback frequency can be measured.

## 11. Frozen histories (C16)

**None.** No database was created, ingested or frozen.

## 12. Matched comparator values

**None.** The `adaptive-matched-fixed-comparator/1` choice is made from a
frozen history, and none exists. No value was chosen, so none is reported.

## 13. Tests and CI (C17)

**Local, `scripts/check.sh --ros` at `6e1daba`: exit 0**

- ruff: all checks passed, and 398 files are already formatted.
- mypy: no issues in 323 source files.
- Repository tests: 77 passed.
- colcon build and test:
  - CTest: 49/49 and 123/123 passed;
  - `colcon test-result`: 3220 test cases, 0 failures, 7 skipped.
- New 05C tests, all passing:
  - `test_beam_path`;
  - `test_load_torque`;
  - the occluder tests in `test_retention_sensors`;
  - `test_targeted_validation` (7);
  - `test_operator_pilot_extension` (14);
  - `test_collection_config_verification` (3).
- **Found by the regression and fixed (C17, `6e1daba`).** The last three
  test files import the ROS packages. They were in the repository suite,
  which `check.sh` runs before building and sourcing the workspace, so
  they failed to collect. They moved to the grasping_control suite. No
  assertion changed.

**GitHub CI on this branch**

| commit | lint, type check and tests | launch tests, repeated |
|---|---|---|
| `5db8a3e` | success | success |
| `826c9c0` | failure (the 05C tests above) | failure (`test_gateway_ros`, `test_cancellation_recovery_ros`, timing) |
| `e9aa2c8` | failure (the 05C tests above) | failure (`test_adapter_integration_ros`: passed in one repeat, failed in the next) |
| `8c0bcbe` to `775fef1` | failure (the 05C tests above) | success (all five runs) |
| `6e1daba` | failure: lint, mypy and the repository tests passed; two launch tests failed on timing (`test_cancellation_recovery_ros`: deadline expired during the ramp; `test_session_lifecycle_ros`: 0.0797 against a 0.0781 bound) | cancelled at the job's 65-minute limit |

The launch-test failures came from runs started together on the shared
runners: six runs were queued at once. The failing tests exercise code 05C did not change: the
gateway, cancellation and adapter timing. Each failure was a timing
assertion, and each test also passed in another repeat or run. The
token available here cannot cancel superseded runs.

The launch-test code and the code it tests are the same in `8c0bcbe` to
`6e1daba`, and all five intermediate runs passed the repeated launch
tests. `6e1daba`'s failures therefore count as load-dependent timing
failures, the residual flakiness 05B documented
(`ci-launch-test-root-cause.md`), not as a 05C regression. The CI result
on this document's commit, which ran without the queue, is in the final
report.

## 14. Research constraints

- No simulator ground truth reached the monitor or any application
  record. The evaluator ran offline and its files are kept apart.
- No evaluator label was used as a confirmation. No confirmation of any
  kind entered an experience database.
- No human annotation was fabricated. No synthetic confirmation exists.
- No reserved evaluation scenario was run. All trials were in the
  development split.
- No future information was used: the gates were declared before the
  run, and the criterion and thresholds were unchanged.
- No memory configuration change, and no parameter change beyond what the
  experiments declared.
- No cross-gripper transfer. No hardware claim. No E1 or E2.

## 15. Blockers

1. **No authorised confirmation source (research blocker).**
   - With the two-beam layout, closing-axis motion is unobservable, which
     produced 4 false successes on the Franka.
   - Removing the blocker needs a change of sensing, for example a beam
     or another measurement along the closing axis, then a new declared
     validation on new trials.
   - A change of threshold cannot remove it.
   - It blocks C09, C10 and C12 to C16.
2. **The operator pilot awaits annotation.** It needs a person.
3. **Intermittent launch-test failures on loaded CI runners.** These are
   timing-sensitive tests: `test_gateway_ros`,
   `test_cancellation_recovery_ros`, `test_session_lifecycle_ros` and
   `test_adapter_integration_ros` (a joint state stamped ahead of the
   clock). They failed in branch runs
   that started together. 05C changed none of the code they test, and no
   assertion was weakened.

## 16. Recommendation for 05D

1. **Decide on the sensing change** that removes the closing-axis blind
   spot: a third beam along the closing axis, or a measurement of the
   object's position relative to the fingers. Then declare a new
   validation of the same form: new trials, the same gates, and the
   closing-axis and rotation modes for both grippers.
2. **Decide how criterion v2 treats rotation in the grasp.** It is
   translational, and the bottom beam reports tilt. That disagreement
   should be settled as a definition, before the next validation, not
   after it.
3. **Arrange the operator annotation** of the 32-trial package. It can
   test failure detection now.
4. **Collect only after a source passes.** Then run C09 to C16 as planned.
   E1 and E2 stay blocked until a frozen history exists and is approved.
5. **Treat the remaining timing-sensitive launch tests** as a separate CI
   task.

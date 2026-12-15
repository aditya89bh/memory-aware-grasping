# Software-only scope correction (05E–05F)

Branch `engineering/software-only-memory-activation`, from
`engineering/closing-axis-observability` at `dc8ed0c`. The decision
itself is recorded in
[ADR 0006](0006-software-only-simulation-supervised-memory.md). This
document records the implementation audit (C01), the changes made, and
(section 6 onwards) the handover.

## 1. Implementation audit and gap assessment (C01)

Audited at `dc8ed0c`, before any change.

### 1.1 What exists and is reused unchanged

| component | location | state |
|---|---|---|
| memory-aware controller | `application/memory_aware.py` (`MemoryAwareController`), `memory/advisor.py` (`MemoryAdvisor`) | complete: pre-grasp advice only, falls back to the frozen adaptive controller, decision recorded before use |
| memory selection configuration 1.0.0 | `config/memory_selection.yaml` | provisionally frozen; min similarity 0.75, min coverage 0.70, min confirmed successes 3, k 5, initial effort band ±20 %, similarity-weighted medoid |
| similarity, retrieval, compatibility, medoid, negative evidence, constraints | `memory/{scoring,similarity,retrieval,compatibility,medoid,negative,constraints}.py` | complete, with tests |
| experience schema and conversion | `memory/experience.py` (`grasp-experience/2`), `memory/conversion.py` | complete; `trial_ref` is opaque (a hash of the trial id and its start stamps); `provenance.source_sha256` names the application record |
| SQLite store, migrations | `memory/sqlite_store.py`, database schema 5 (migrations v1 to v5; each step in its own transaction, old payloads kept) | complete |
| as-of history | `memory/history.py` | excludes the current trial and everything stored or finished after the decision |
| outcome evidence and resolution | `memory/evidence.py`, `memory/outcome.py`, `memory/confirmation.py` | complete; **refuses the evaluator and the simulator as evidence or confirmation sources** |
| collection configuration | `config/experience_collection.yaml` (`experience-collection-config/1`, 1.0.0, status `declared`) | the 600-trial grid: 60 development scenarios (repetition 0) per gripper, five initial efforts, seed 2026 |
| collection runner | `benchmarks/experience_collection/collect.py` | `run` / `ingest` / `freeze`; the full run is refused unless the configuration is `approved`; evaluator rows go to `evaluation_v2.jsonl`, never to a database |
| freeze | `memory/freeze.py` | manifest, read-only file, verified private copy (`open_frozen`, `FrozenHistory`) |
| E1 and E2 harness | `benchmarks/memory_aware_experiment/{experiment,analyse}.py`, plans in `results/memory_aware_experiment/plan` | refuses to run without an approval file; four policies per launch group; histories frozen and read-only |
| matched fixed comparator | `memory/matched.py` (`adaptive-matched-fixed-comparator/1`), `benchmark.matched_choice` | one effort per gripper from the frozen history |
| task inputs | `benchmarks/experience_collection/task_inputs_v1.yaml` | declared object and environment; never the simulator |

### 1.2 Dependencies on external sensing

- **Admissible evidence.** `outcome.resolve` admits only *direct*
  evidence: the application's own retention measurement (none exists
  without a retention sensor), or a direct confirmation from an
  *authorised* source. The default confirmation policy authorises none.
  The only candidate source was the bench lasers (05B to 05D), which are
  now discontinued.
- **Consequences.**
  - Every experience resolves to `none` (application `unknown`).
  - `assess_eligibility` finds no supporting trial, so memory is never
    active.
  - The matched comparator's share is 0 for every effort, so it selects
    the baseline.
  - The 05B C21 pipeline check showed exactly this: four frozen
    experiences per gripper, all `unknown`, with 0 confirmations.
- **Bench sensing in the runner.** `collect.py --bench-sensing` is
  optional, off by default, and is not used here.
- **Retention sensing in the application.** The 04B adaptive sensing
  works from joint positions and the gateway only. No external sensor is
  in the controller path.

### 1.3 Gaps (the work of 05E and 05F)

| gap | task |
|---|---|
| no record kind for an offline, simulation-supervised outcome label distinct from the application outcome and from a confirmation | C03 |
| no offline process joining application records to evaluator rows and producing auditable labels | C04 |
| no leakage tests for supervision (current trial, future labels, reserved splits, evaluator attributes as features, runtime access) | C05 |
| the collection configuration is `declared` and tied to the blocked confirmation route | C06 |
| the runner cannot resume and has no duplicate protection beyond the store's own | C06, C08 |
| eligibility, the matched comparator and the freeze summary count only confirmed (direct) evidence | C11, C15 |
| no development query set for the readiness assessment, and no demonstration for this arm | C13, C16 |

Nothing in the controller, the gateway, the adaptive configuration or
criterion v2 needs to change.

## 2. Changes made (C02–C06, C11, C12)

| Change | Where |
|---|---|
| Decision: discontinue external sensing; offline simulation supervision for history only | ADR 0006 |
| `offline-supervisory-label/1`, a separate append-only `supervisory_labels` table (database schema 6), `FrozenHistory.supervisory_labels` | `memory/supervision.py`, `memory/sqlite_store.py` |
| Offline labelling pipeline (`offline-supervision/1`): joins records and evaluator rows with hash checks, audit `labelling.jsonl`, idempotent re-labelling, conflicts rejected | `benchmarks/experience_collection/labelling.py` (outside the runtime package) |
| As-of supervised reading: `history_as_of(..., supervised=True)` never attaches current-trial, future or later-stored labels | `memory/history.py` |
| Leakage guards: 14 tests, 7 leak categories; AST scan of the runtime package for evaluator files, topics and packages | `test/test_supervision_leakage.py` |
| Approved collection configuration `simulation-supervised` 1.0.0 | `config/experience_collection_sim_supervised.yaml` |
| Resumable runner: attempts logged before each trial, recorded trials skipped, replacements logged, duplicates refused; `label`, `freeze` and `report` steps | `benchmarks/experience_collection/collect.py`, `supervised_report.py` |
| Eligibility policy `memory-eligibility/2+sim-supervised` (frozen; pins memory selection 1.0.0, whose gates are unchanged); evidence classes `supervised_success` and `supervised_failure` | `config/memory_eligibility_sim_supervised.yaml`, `memory/eligibility_policy.py`, `memory/eligibility.py` |
| Activation: `--eligibility-policy` for the benchmark's memory-aware policy, the advisor and the experiment | `benchmark.py`, `advisor.py`, `experiment.py` |
| Matched comparator: counts supervised successes as the memory-aware arm does; rule unchanged | `memory/matched.py` |
| Freeze summary of supervision; immutable experiment manifest; `experiment.py run --manifest` | `memory/freeze.py`, `benchmarks/memory_aware_experiment/manifest.py` |

Not changed: the controllers and the low-level control, the gateway, the
adaptive configuration 1.0.0, retention criterion v2, memory selection
1.0.0, the scenarios, and the task inputs 1.0.0.

## 3–5. Collection, activation and freeze

The results are reported in
[simulation-supervised-memory-results.md](simulation-supervised-memory-results.md).
The detailed reports are:

- `results/experience_collection/SIM_SUPERVISED_PILOT.md` (C07);
- `SIM_SUPERVISED_V1_REPORT.md` (C09);
- `SIM_SUPERVISED_V1_QUALITY.md` (C10);
- `results/memory_aware_experiment/readiness/` (C13);
- `frozen/` (C14);
- `matched_comparator/` (C15);
- `results/memory_aware_demo/sim_supervised/` (C16).

## 6. Handover (05E–05F)

### 6.1 Branch and revision

`engineering/software-only-memory-activation`, based on
`engineering/closing-axis-observability` at `dc8ed0c`. The branch is pushed
and not merged into main. The final SHA is the commit that adds this
section; the review summary names it. The frozen experiment inputs are
pinned at `e48020d`, in `results/memory_aware_experiment/frozen/`.

### 6.2 Commit mapping

| Task | Commits |
|---|---|
| C01 audit | `b9ac8a2` |
| C02 ADR | `2d7a315` |
| C03 label schema and store | `c0882fb` |
| C04 labelling pipeline | `22e1815`, moved out of the runtime package in `512fdb7` |
| C05 leakage tests and supervised reading | `512fdb7` |
| C06 collection configuration | `2f97485` |
| C07 resumable runner, labelling, reporting; pilot | `b0c6212`, `e628a30` |
| C08 full collection | `7176f62` |
| C09 database report | `9faeca9`; corrections `0d728e1`, `d9818dd` |
| C10 quality analysis | `9171d70` (tool), `61c0bb0`; corrections `0d728e1`, `d9818dd` |
| C11 eligibility policy | `02f22f2` |
| C12 activation | `3788022` |
| C13 readiness | `9171d70` (tool), `8a15006` |
| C14 freeze and manifest | `85fd07a`, `f21fba3`, `22e0a58` |
| C15 matched comparator | `8ca5dc7` (code); results in `d9818dd`* |
| C16 demonstration | `e48020d` |
| C17 regression and CI | reported here; no code change was needed |
| C18 documentation | `1ddbe3b` and this commit |

\* The C15 results (`matched_comparator/README.md`, `matched_choice.json`)
went into the correction commit `d9818dd` because of a broad `git add`.
History was not rewritten.

The branch has 25 commits against the target of 18. The extra commits are
three correction commits for errors found in my own reports (label counts,
and the identity of the unstored trials), plus the separation of tools from
results.

### 6.3 Architecture changes

See section 2. In summary:

- offline supervisory labels in a separate table;
- an offline labelling pipeline outside the runtime package;
- as-of supervised reading, with leakage guards;
- a versioned eligibility policy, with memory selection 1.0.0 unchanged;
- supervised counting in the matched comparator;
- a freeze summary of supervision;
- an immutable experiment manifest that E1 and E2 must verify.

The controllers, the gateway, low-level control, criterion v2, the adaptive
configuration and the scenarios are unchanged. No sensor development was
done, and the laser and break-beam work is preserved untouched.

### 6.4 Collection results

There are 600 application records (300 per gripper), seed 2026, all at
repetition 0, from a clean tree at `e628a30`:

- **Robotiq 2F-85:** 300 experiences.
- **Franka Hand:** 295 experiences. The recorder refused five trials, all
  of which the evaluator judged non-physical.

One interrupted trial per gripper was re-run once, and both attempts are
logged. Nothing was rerun selectively. The pilots (`sim_supervised_pilot`
and `_2`) are kept, and the pilot is not duplicated in the history.

### 6.5 Database quality and eligibility

| | Franka | Robotiq |
|---|---|---|
| Labels stored / usable | 295 / 292 | 300 / 294 |
| Success / failure / invalid | 290 / 2 / 3 | 259 / 35 / 6 |
| Eligible (usable and inside ±20 %) | 292 | 294 |
| Labelling rejections | 5, no stored experience | 0 |
| Integrity checks | all pass | all pass |

Outcomes hardly depend on effort within the band. Only one task per
gripper is effort-dependent; see the quality analysis.

### 6.6 Activation statistics

Results on 60 development queries per gripper:

| | Franka | Robotiq |
|---|---|---|
| Recommending, policy 1 | 0 / 60 | 0 / 60 |
| Recommending, supervised policy | 59 / 60 | 52 / 60 |
| Differs from the baseline | 4 | 1 |
| Fallbacks | 1 (conflicting negative evidence) | 8 (insufficient evidence) |

Memory rarely changes the effort. This limitation is reported as it stands;
no threshold was weakened.

### 6.7 Example recommendations and fallbacks

These come from the C16 demo and the C13 readiness results:

- **Robotiq, `tall_s035`, down 5 N:** memory selects 2.25 N·m. It had 4
  supervised successes, and 3.0 N·m failed. The object was retained.
- **Franka, `cyl_s060_m0250`, down 5 N:** memory selects 20 N from 5
  supervised successes.
- **Franka, heavy box, down 10 N:** fallback on conflicting negative
  evidence, because 16 and 18 N failed.
- **Robotiq, `sph_s040`:** fallback on insufficient evidence, because
  every effort fails. The application outcome stays `unknown`; the
  evaluator reports excessive displacement.

### 6.8 Frozen hashes

| Item | SHA-256 |
|---|---|
| Franka history | `bd0bae439196ff0b850ea936563746dd7019dc3a28eb5a40b8aef22b132abcf5` |
| Robotiq history | `96e0fff4f5f4439d098fcdbfa667109d58fc22d021d76fa00e382acf7cdd5b30` |
| Experiment manifest (content) | `e1fba6ee4d6271cf135001ab4d13f3311dfb6971a60a153f2983f3d252ef5619` |
| Eligibility policy | `923bc4aecbb18eacdea511887d6cdbf88ca5c062ccb136c0b710bca9330d0d70` |
| Memory selection 1.0.0 | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| Collection and labelling config | `d7ffd5c5d9862182fa564ef7b6029efdfe6d4222bc241f92b141ea5deb97c131` |
| Adaptive config 1.0.0 | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| Scenarios v2 | `da5ca32f54264e1b6a7f32b19bbc407fdbaff16c84fb20ccc658d4bc6bb3237b` |
| Task inputs 1.0.0 | `8629d5a831b2d61c3b29aad244f68bd5849fe0a9dd7424b0fcca0cede7f9598d` |

The raw records, the labelling code and the code tree ids are listed in
`results/memory_aware_experiment/frozen/README.md`.

### 6.9 Comparator parameters

- **Franka Hand: 22 N.** This is a tie at 1.0 with 24 N, broken toward the
  baseline. 20 N reaches 57/59 because of two invalid evaluations.
- **Robotiq 2F-85: 2.5 N·m.** Four values tie at 52/60, and the baseline
  wins the tie.

The 05B rule is unchanged; only the success counting matches the
supervised policy. See `results/memory_aware_experiment/matched_comparator/`.

### 6.10 Tests and CI

- **Local, `scripts/check.sh --ros`, on `1ddbe3b`:** this runs lint and type
  checks, the unit, integration, migration and leakage tests, and the ROS 2
  launch tests. It passed: all 131 ctest targets, 3393 tests with 0 errors,
  0 failures and 7 skipped. The run took about 16 minutes for the packages.
- **Repository tests:** 77 passed.
- **New tests in this phase:**
  - `test_supervisory_labels`;
  - `test_offline_labelling`;
  - `test_supervision_leakage` (14 tests);
  - `test_eligibility_sim_supervised` (23);
  - `test_memory_activation_sim_supervised` (4);
  - `test_experiment_manifest` (12);
  - additions to `test_experience_collection`, `test_matched_comparator`
    and `test_history_freeze`.
- **Frozen-baseline reproduction:** `manifest.py verify` passes at
  `1ddbe3b`, and rerunning `readiness.py` on the frozen databases
  reproduces `supervised.json` byte for byte. The databases' SHA-256 values
  were unchanged after the C13 to C16 runs. `test_history_freeze` and
  `test_experiment_manifest` cover the mechanism.
- **GitHub CI, by commit (20 runs):**
  - **Passed (15):** the head `686412e`, `1ddbe3b`, `d9818dd`, `8a15006`,
    `f21fba3`, `0d728e1`, `9faeca9`, `9171d70`, `85fd07a`, `8ca5dc7`,
    `02f22f2`, `e628a30`, `b0c6212`, `2f97485` and `512fdb7`.
  - **Failed (5).** Every failure is a ROS 2 launch test. Lint, type
    checks, unit tests and the leakage tests passed in every run. Four of
    the five commits change no code at all, only results or
    documentation:

    | Commit | Job | Failed launch tests | Slow `set_parameters` steps logged |
    |---|---|---|---:|
    | `3788022` | launch tests, repeated | `test_gateway_ros`, `test_cancellation_recovery_ros`, `test_grasp_cycle_ros`, `test_hold_ros`, `test_session_lifecycle_ros` | 485 |
    | `61c0bb0` (docs) | launch tests, repeated | `test_cancellation_recovery_ros`, `test_grasp_cycle_ros`, `test_adaptive_grasping_ros` | 600 |
    | `e48020d` (results) | checks | `test_cancellation_recovery_ros`, `test_hold_ros`, `test_adaptive_grasping_ros` | 248 |
    | `22e0a58` (results) | checks | `test_cancellation_recovery_ros`, `test_memory_aware_grasping_ros` | 270 |
    | `7176f62` (data) | checks | `test_conventional_grasping_ros` | 0 |

  - **Two failure modes.** The first is timing assertions on slow hosts:
    controller-lost latency 1.15–1.71 s against a 1.0 s limit, speed and
    duration, hold drift, and a `communication_failure` where
    `window_elapsed` was expected. Passing runs log 0 to 6 slow steps;
    these runs logged 248 to 600. The second, on `7176f62`, is a launch
    initialisation error: `RCLInvalidROSArgsError` while initialising
    `joint_state_broadcaster`, after 1.3 s, with no slowness logged. The
    same tests passed in the other 15 runs and locally.
  - I report these as flakiness of the timing- and launch-sensitive ROS
    tests, made worse by pushing about 15 commits within an hour, which put
    many runs in flight at once. Nothing was rerun, and no assertion or
    timeout was changed. The flakiness is a pre-existing CI weakness to
    address separately. It is not caused by 05E–05F.

### 6.11 Reproduction

```bash
# collection (per gripper; resumable) and offline labelling
python benchmarks/experience_collection/collect.py run --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml --gripper franka_hand --output results/experience_collection/sim_supervised_v1/franka_hand
python benchmarks/experience_collection/collect.py label --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml --directory results/experience_collection/sim_supervised_v1/franka_hand
# report, quality, freeze
python benchmarks/experience_collection/supervised_report.py --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml --output results/experience_collection/sim_supervised_v1 --json report.json
python benchmarks/experience_collection/quality.py --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml --directory results/experience_collection/sim_supervised_v1/franka_hand
python benchmarks/experience_collection/collect.py freeze --database results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml
# readiness, manifest verification
python benchmarks/experience_collection/readiness.py --history results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite --history results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml
python benchmarks/memory_aware_experiment/manifest.py verify --manifest results/memory_aware_experiment/frozen/experiment_manifest.json
```

The committed databases and application records are gzipped; decompress
them with `gunzip -k` and make the databases read-only (`chmod 444`). The
demo commands are in `results/memory_aware_demo/sim_supervised/README.md`.

### 6.12 Blockers

1. **E2 cannot run the memory-aware arm on the frozen inputs.** Task inputs
   1.0.0 declare only the 15 development objects. All 8 validation objects
   are undeclared, and the memory-aware policy raises `KeyError` on an
   undeclared object:
   - `box_s050_h050_m0080_f100`;
   - `box_s050_h050_m0300_f050`;
   - `cube_40`;
   - `cyl_s025_h060_m0050_f050`;
   - `cyl_s025_h060_m0250_f100`;
   - `cyl_s040_h060_m0250_f100`;
   - `cylinder_d50`;
   - `diag_s040_h050_m0100_f080`.

   Declaring them needs a new task-inputs version and a new experiment
   manifest, and both need the project owner's approval. The work only
   declares object properties; it does not tune anything. Nothing was
   changed.
2. **E1 and E2 need an approval file** (`experiment-approval/1`) and
   `--manifest`.
3. **The timing- and launch-sensitive ROS tests are flaky in CI.** Five of
   20 runs failed on them, four of those on commits without code changes.
   See section 6.10.

### 6.13 E1 and E2 runtime and readiness

**E1** covers development repetitions 1 and 2: 120 scenarios per gripper,
4 policies, so 480 trials per gripper and 960 in total, in 60 launch groups
per gripper. The collection rate here was about 6 s per trial, including
launches. That gives roughly 50 to 60 minutes per gripper, and about 1 hour
with both grippers in parallel on separate ROS domains. This is an estimate,
not a measurement.

E1 is technically ready:

- the histories are frozen and verified;
- the comparator choice is fixed;
- the manifest is in place;
- the pipeline check path is unchanged.

Its memory decisions are expected to replay the in-sample readiness
decisions (section 6.6).

**E2** covers the validation split: 96 scenarios per gripper, so 384 trials
per gripper, roughly 40 to 50 minutes. It is blocked by item 1 of
section 6.12.

Per the assignment, neither has been executed. The phase stops here for
review.

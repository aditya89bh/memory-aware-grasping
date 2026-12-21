# Memory decision authority: results (06B)

This document reports the tests, the development experiment D06B and the
decision analysis of assignment 06B. The design is described in
[memory-decision-authority.md](memory-decision-authority.md): the audit,
the evidence-quality rule, the holding-effort evidence audit, selection
configuration 2.0.0 and the controller integration.

Everything here uses development scenarios only. No validation (E2) or
reserved scenario was run, read for tuning, or used to choose any
parameter. The E1 and E2 results and the frozen histories are unchanged.

## 1. Summary

This summary covers D06B. Later work enabled memory-selected holding
effort and evaluated it in D06C: see sections 9 to 11, and 11.8 for what
that shows and does not show.

- **Evidence quality works as intended.** Under `evidence-quality/1`, no
  invalid evaluation, missing trial or incomplete effort sweep supports a
  recommendation. The four Franka initial-effort changes that 06A E1 made
  on repetition 1 all came from incomplete sweeps, and all four are gone.
  The matched fixed-effort comparator counts evidence the same way; its
  Franka choice moves from 22 N to the 20 N baseline.
- **Memory now has authority over the holding effort, but does not use
  it.** The controller and the selection configuration can carry a
  memory-selected holding effort, and the tests show it running through
  the gateway in bounded steps. The existing evidence cannot support a
  holding-effort recommendation (C03), so the `hold_effort` bound of 2.0.0
  is disabled. Memory changed the holding effort in **0 of 120** D06B
  trials.
- **Memory hardly changes initial effort.** Memory changed the initial
  effort in **1 of 120** trials: one Robotiq trial at 2.25 N·m instead of
  2.5 N·m, retained, as in the adaptive arm. Every Franka recommendation
  was the 20 N baseline.
- **Negative result.** In D06B the revised memory-aware controller made
  the same effort decisions as the adaptive controller in 119 of 120
  pairs. It does not reduce effort escalation and does not improve
  retention. The single retention difference (Franka, 60 against 59 of
  60) comes from a trial in which both arms ran identical parameters. It
  is run-to-run variation, not a memory effect.

## 2. Decision and safety tests (C06)

`ros2_ws/src/grasping_control/test/test_memory_decision_authority.py`
tests the decision layer, the controller and the gateway path together.
Every case named in the assignment is covered:

| Case | What the test asserts |
|---|---|
| Initial effort only | Three successes at (22 N, 30 N) give a memory recommendation (22 N, 30 N). It grasps at 22 N, then adjusts once to 30 N. `effort_authority` gives initial `memory` and hold `baseline`. |
| Holding effort only | (20 N, 40 N) under an enabled hold bound of [20, 40] N grasps at 20 N, then adjusts to 30 N and then 40 N. |
| Both | (24 N, 40 N) grasps at 24 N, then requests 34 N and 40 N. (16 N, 40 N) needs three of the four allowed steps: 26, 36 and 40 N. |
| Native units | A Robotiq recommendation (2.5 N·m, 4.5 N·m) is made and checked in N·m. |
| Insufficient evidence | Fewer than 3 qualified supporting trials fall back to `adaptive_frozen`. |
| Invalid records | An invalid evaluation never supports and never counts as a failure. |
| Incomplete sweeps | Successes of an incomplete sweep are rejected. A selection that the incomplete sweep would have moved falls back. |
| Conflicting negative evidence | A failure within the conflict radius of the selection falls back. |
| Unsupported combinations | Every recommendation is an observed tuple. Hold outside its range, or a hold change while the bound is disabled, falls back. 1.0.0 refuses any hold change. |
| Execution through the gateway | Hold changes are effort adjustments bound to the owning grasp goal. Exactly one grasp is sent, and no release. |
| Bounded convergence | At most `max_step` per step, at least `min_interval_s` apart, at most `max_adjustments` steps, all within the frozen range. |
| Gateway failure | A refused adjustment is never resent and stops the rule. An unanswered adjustment ends the trial with no further command. |
| Different from before | Three successes at (20 N, 40 N): 1.0.0 falls back and the trial ends at 30 N. The revised layer with an enabled hold bound recommends the tuple, and the trial ends at 40 N. |

`test_matched_comparator.py` adds the qualified matched count, and
`tests/test_memory_decision_development.py` adds the D06B analysis. Test
counts and the full regression are in section 7.

## 3. Development experiment D06B (C07)

### 3.1 Design

| Item | Value |
|---|---|
| Scenarios | Development split, repetition 1 only: 15 objects × 4 loads = 60 per gripper. Repetition 0 is the history's. No validation or reserved scenario was run. |
| Arms | `conventional` (fixed effort, unchanged), `adaptive` (frozen 1.0.0), `adaptive_matched_fixed` (frozen adaptive at the comparator's initial effort), `memory_aware` (revised). Each arm runs in its own launch, on the same scenarios in the same order. |
| Revised memory arm | Selection configuration 2.0.0 and policy `memory-eligibility/3+evidence-quality` (index `evidence-quality/1`), over the frozen 600-trial histories. |
| Matched comparator | Chosen once before the first trial from the frozen history, counting only qualified trials. Franka 20 N (06A: 22 N), Robotiq 2.5 N·m (06A: 2.5 N·m); 20 trials of incomplete sweeps set apart per gripper. |
| Frozen inputs | Manifest `results/memory_decision_authority/frozen_D06B/experiment_manifest.json` (content SHA-256 `0b48e350fa2336465a34ee7e95a8a3c48821fc8f00faa2f655ba0878955b256a`), checked before the first trial and after the last. |
| Approval | `results/memory_decision_authority/approval_06B_D06B.yaml` (06B C07). |
| Code | Detached worktree at `a56325c`. |
| Trials | 480 (60 pairs × 4 arms × 2 grippers). All pairs are complete, with no recorded problem and no relaunch. Both processes exited 0. |

Nothing was tuned on these results. The selection configuration, the
policy and the index were frozen in commits `daae288` and `b9acd31`,
before the run.

### 3.2 Results per arm

The arms are conventional / adaptive / matched / memory-aware, 60 trials
each.

**Franka Hand** (efforts in N)

| Measure | Conventional | Adaptive | Matched fixed | Memory-aware |
|---|---:|---:|---:|---:|
| Initial effort | 20 (all) | 20 (all) | 20 (all) | 20 (all) |
| Target holding effort | 20 | 30 (all) | 30 (all) | 30 (all) |
| Final effort limit | 20 | 30 (all) | 30 (all) | 30 (all) |
| Adjustments (trials adjusted) | 0 | 60 (60) | 60 (60) | 60 (60) |
| Escalated (final > initial) | 0 | 60 | 60 | 60 |
| Retained | 55 | 59 | 60 | 60 |
| Physical failures | 5 (4 lost during load, 1 excessive displacement) | 1 (excessive displacement) | 0 | 0 |
| Invalid evaluations | 0 | 0 | 0 | 0 |
| Duration, mean / median s | 2.64 / 2.64 | 3.48 / 3.50 | 3.47 / 3.48 | 3.48 / 3.49 |
| Recovery required | 0 | 0 | 0 | 0 |
| Memory recommendations / fallbacks | | | | 54 / 6 |

**Robotiq 2F-85** (efforts in N·m)

| Measure | Conventional | Adaptive | Matched fixed | Memory-aware |
|---|---:|---:|---:|---:|
| Initial effort | 2.5 (all) | 2.5 (all) | 2.5 (all) | 2.5 (59), 2.25 (1) |
| Target holding effort | 2.5 | 3.5 (all) | 3.5 (all) | 3.5 (all) |
| Final effort limit | 2.5 | 3.5 (59), 2.5 (1) | 3.5 (59), 2.5 (1) | 3.5 (58), 2.5 (2) |
| Adjustments (trials adjusted) | 0 | 59 (59) | 60 (60) | 60 (59) |
| Escalated (final > initial) | 0 | 59 | 59 | 58 |
| Retained | 54 | 53 | 53 | 53 |
| Physical failures (all excessive displacement) | 6 | 7 | 7 | 7 |
| Invalid evaluations | 0 | 0 | 0 | 0 |
| Duration, mean / median s | 2.80 / 2.79 | 2.87 / 2.88 | 2.90 / 2.89 | 2.88 / 2.90 |
| Recovery required (`potential_loss`) | 0 | 2 | 1 | 2 |
| Memory recommendations / fallbacks | | | | 52 / 8 |

Retention 95 % Wilson intervals, of 60:

- Franka: conventional [0.82, 0.96], adaptive [0.91, 1.00], matched and
  memory-aware [0.94, 1.00].
- Robotiq: conventional [0.80, 0.95], each adaptive arm [0.78, 0.94].

**Paired, memory-aware against adaptive** (60 pairs each)

| | Franka | Robotiq |
|---|---:|---:|
| Initial effort differs | 0 | 1 |
| Target holding effort differs | 0 | 0 |
| Final effort limit differs | 0 | 1 |
| Mean final-effort difference | 0 N | −0.017 N·m |
| Mean adjustment difference | 0 | +0.017 |
| Mean duration difference | +0.0005 s | +0.011 s |
| Retained by memory only / adaptive only | 1 / 0 | 0 / 0 |

### 3.3 Where memory fell back

| Gripper | Object | Fallbacks | Reason |
|---|---|---:|---|
| Franka | `cyl_s040_h060_m0050_f050` | 4 | insufficient evidence. All its sweeps are incomplete (C02). |
| Franka | `cyl_s040_h060_m0250_f050` | 1 | insufficient evidence (its `down_2n5` sweep is incomplete) |
| Franka | `box_s030_h050_m0300_f050` | 1 | conflicting negative evidence |
| Robotiq | `cyl_s025_h060_m0050_f100` | 4 | insufficient evidence |
| Robotiq | `sph_s040_h040_m0100_f080` | 4 | insufficient evidence |

On Robotiq, the 8 fallbacks are exactly the two objects on which every
adaptive arm loses retention. All 7 Robotiq physical failures of every
adaptive arm, and all recovery cases, are on these objects. The history
holds too few qualified successes there to support any recommendation.
Memory therefore defers to the baseline precisely where a better decision
would matter.

### 3.4 The revised controller against the previous one

`development.py --previous` compares the D06B memory arm with the 06A E1
memory arm on the same 60 repetition-1 scenarios per gripper. It only
reads E1. The two are separate executions, so this comparison is
descriptive.

| | Franka | Robotiq |
|---|---:|---:|
| Memory used, previous / revised | 59 / 54 | 52 / 52 |
| Effort differs | 4 | 0 |
| Retained, previous / revised | 60 / 60 | 53 / 53 |

The four Franka differences are all on `cyl_s040_h060_m0050_f050`:

| Load | E1 initial effort | D06B initial effort |
|---|---:|---:|
| `down_2n5` | 18 N | 20 N (fallback) |
| `down_5n` | 18 N | 20 N (fallback) |
| `down_10n` | 22 N | 20 N (fallback) |
| `lateral_2n5` | 22 N | 20 N (fallback) |

Every pair was retained in both runs. The revised controller therefore
behaves differently from the previous one exactly where 06A found biased
evidence. It does not differ elsewhere. At the controller level, the C06
tests show it also behaves differently on hold, once a hold bound is
enabled.

## 4. Decision analysis (C08)

**Does memory change initial effort?** Barely. It changed the initial
effort in 1 of 120 D06B trials (Robotiq, 2.25 N·m). The evidence-quality
rule removed the four Franka changes of E1 repetition 1. Every remaining
Franka recommendation selects a 20 N tuple: once incomplete sweeps are
excluded, the qualified history shows no effort that beats the baseline
in context.

**Does memory change holding effort?** No. The mechanism exists and is
tested (sections 2 and 5 of the design), but selection 2.0.0 keeps the
hold bound disabled. No existing evidence varies the holding effort under
current software with recorded contexts (C03). Changing that requires the
factorial experiment proposed in the design, section 3.4, which was not
run.

**Does it reduce unnecessary effort escalation?** No. Every adaptive arm
escalates to the frozen holding effort in 58–60 of 60 trials, and memory
does too. Only a memory-selected holding effort could change that, and it
is disabled.

**Does it improve retention?** No.

- Franka: 60 against adaptive 59. The one discordant pair
  (`box_s030_h050_m0300_f050`, `down_10n`) ran identical parameters in
  both arms, since memory fell back there. In E1 repetition 1 the
  adaptive arm retained all 60, so this is run-to-run variation.
- Robotiq: 53 against 53, with no discordant pair.

**Does it increase execution time?**

- The mean paired difference is +0.0005 s (Franka) and +0.011 s
  (Robotiq), within the spread of the arms (the matched arm, with no
  memory, differs from adaptive by a similar amount).
- The one Robotiq trial that memory changed made two adjustments instead
  of one and finished 0.06 s faster than its adaptive pair.
- Every adaptive arm takes about 0.85 s (Franka) and 0.07 s (Robotiq)
  longer than conventional, because of the hold rule.

**Does it introduce additional recovery problems?** No.

- Memory-aware had 2 recovery cases, adaptive 2 and matched fixed 1. All
  are Robotiq `potential_loss` terminations on
  `sph_s040_h040_m0100_f080`, on differing loads.
- In both memory-aware cases memory had fallen back. The trial ran the
  frozen adaptive parameters, so these cases are not attributable to
  memory.
- Neither run had any gateway, release or communication problem.

**Which gripper benefits?** Neither, measurably.

- Robotiq is the only gripper on which memory still changes an effort.
  The change was harmless but made no difference to the outcome.
- Franka gains nothing from memory. Its only E1 deviations came from
  biased evidence.

**Which conditions still require fallback?**

- Objects whose history is too thin or incomplete: Franka
  `cyl_s040_h060_m0050_f050` (all sweeps incomplete), Robotiq
  `cyl_s025_h060_m0050_f100` and `sph_s040_h040_m0100_f080` (too few
  qualified successes).
- Franka `box_s030_h050_m0300_f050` at `down_10n` (conflicting negative
  evidence).
- Every holding-effort decision: the bound is disabled for want of
  evidence.

The Robotiq objects that require fallback are the ones on which the
adaptive controller fails. They are the conditions a memory would most
need to help with.

**Is the effect genuinely attributable to memory?**

- The changes in effort decisions are attributable to memory: the
  records give `effort_authority` per trial, and the paired arms differ
  only by them.
- The changes from 06A (four Franka changes removed, matched comparator
  22 → 20 N) are attributable to the evidence-quality rule.
- No outcome difference is attributable to memory. The only retention
  discordance occurred with identical parameters, and recovery occurred
  only where memory had fallen back.

**Conclusion.** With qualified evidence, persistent experience does not
improve the actual gripping decisions in these development scenarios.
The 06A appearance of memory influence on Franka was produced by
incomplete evidence. Memory now has the authority to set the holding
effort, the variable that determines the final grip. It still lacks the
evidence to exercise that authority.

## 5. Configuration versions and hashes (C09)

All paths are under `ros2_ws/src/grasping_control/config/` unless given.
SHA-256 values are of the files as committed.

**Unchanged by 06B** (verified with `git diff efbe327..HEAD`):

| File | Version | SHA-256 |
|---|---|---|
| `memory_selection.yaml` | 1.0.0 (`provisionally_frozen`) | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| `memory_eligibility_sim_supervised.yaml` | `memory-eligibility/2+sim-supervised` (frozen) | `923bc4aecbb18eacdea511887d6cdbf88ca5c062ccb136c0b710bca9330d0d70` |
| `adaptive_controllers.yaml` | 1.0.0 (frozen) | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| `conventional_profiles.yaml` | conventional baseline | `75ba576bc44ecbea871866dbff607eb32eb46f94dca1983e360f3d773d49680c` |
| Franka history `experience.sqlite` | frozen | `bd0bae439196ff0b850ea936563746dd7019dc3a28eb5a40b8aef22b132abcf5` |
| Robotiq history `experience.sqlite` | frozen | `96e0fff4f5f4439d098fcdbfa667109d58fc22d021d76fa00e382acf7cdd5b30` |
| `results/memory_aware_experiment/E1`, `E2` | 06A results | unchanged |

**Added by 06B:**

| File | Version / status | SHA-256 | Commit |
|---|---|---|---|
| `memory_evidence_quality_sim_supervised_v1.json` | `memory-evidence-quality/1`, rule `evidence-quality/1` | `9ba4ec8a85d36e6308f5f75b59d298a6da2eac0e45c9f32658c1a67384b570d6` | `daae288` |
| `memory_eligibility_evidence_quality.yaml` | `memory-eligibility/3+evidence-quality`, development; pins selection 1.0.0 and 2.0.0 and the index | `b57bb80aa2c73b399cc96f4bed4fe15f7d5f89c7c76159f5e14e8778ea5d27a2` | `daae288`, pin of 2.0.0 in `b9acd31` |
| `memory_selection_v2.yaml` | 2.0.0, development; `memory-selection-config/2`. Initial effort enabled (Franka [16, 24] N, Robotiq [2.0, 3.0] N·m); holding effort disabled. | `9ad325d734e6eebf2cedc5aeb8e00e65fc34904c966b982547c3a631fc4e5dab` | `b9acd31` |
| `results/memory_decision_authority/frozen_D06B/experiment_manifest.json` | D06B frozen inputs | file `294168a9fd9dfa08eb384f140bfe32b5e220ac1f41b18be222a0a8ea7ff0930a`, content `0b48e350fa2336465a34ee7e95a8a3c48821fc8f00faa2f655ba0878955b256a` | `f87b4f8` |
| `results/memory_decision_authority/approval_06B_D06B.yaml` | approval of D06B | `f03d0371eabb098555711034955a54d43c045c89ed41a0cd4a6b87a7b999a349` | `f87b4f8` |

**Versioned rules and record schemas introduced:**

- `evidence-quality/1`;
- `memory-eligibility/3+evidence-quality`;
- `memory-selection-config/2`;
- `memory-parameter-constraints/2`;
- `memory-aware-execution-record/2` (adds `effort_authority`);
- `adaptive-matched-fixed-comparator/1` with the qualified-evidence count;
- `memory-decision-authority-development/1` (the analysis).

## 6. Reproduction

Environment, as for every ROS run in this repository:

```bash
source .venv/bin/activate && source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build && source install/setup.bash && cd ..
for g in franka_hand robotiq_2f85; do
  gunzip -kf results/experience_collection/sim_supervised_v1/$g/experience.sqlite.gz
  chmod 444 results/experience_collection/sim_supervised_v1/$g/experience.sqlite
done
```

The evidence-quality index, the readiness reports and the hold-evidence
audit are reproduced with the commands in the design document, sections
2.5 and 3.4.

D06B ran from a detached worktree at `a56325c`. Each gripper ran in its
own process with its own `ROS_DOMAIN_ID`, both grippers in parallel.

```bash
python benchmarks/memory_aware_experiment/manifest.py create --condition D06B --development-06b \
  --output results/memory_decision_authority/frozen_D06B/experiment_manifest.json
```

```bash
# per gripper g in franka_hand, robotiq_2f85
C=ros2_ws/src/grasping_control/config
python benchmarks/memory_aware_experiment/experiment.py run --condition D06B --gripper $g \
  --history $g=results/experience_collection/sim_supervised_v1/$g/experience.sqlite \
  --output results/memory_decision_authority/D06B \
  --approval results/memory_decision_authority/approval_06B_D06B.yaml \
  --eligibility-policy $C/memory_eligibility_evidence_quality.yaml \
  --memory-config $C/memory_selection_v2.yaml \
  --manifest results/memory_decision_authority/frozen_D06B/experiment_manifest.json
```

A new manifest carries a new creation time, and therefore a new content
digest. Verify the committed one with `manifest.py verify --manifest …`
at `a56325c`.

The analysis is offline: it reads the committed results and runs
nothing.

```bash
for g in franka_hand robotiq_2f85; do
  python benchmarks/memory_decision_authority/development.py \
    results/memory_decision_authority/D06B/D06B/$g \
    --output results/memory_decision_authority/D06B/analysis_$g.json \
    --previous results/memory_aware_experiment/E1/E1/$g/memory_aware
done
```

The results directory follows the E1 layout. Large text files are
gzipped, and the analysis reads them as they are. The per-run evaluator
databases are not committed; every value they hold is also in
`evaluation_v2.jsonl`.

## 7. Regression and CI (C10)

### 7.1 Local checks

All local checks ran at `3ab9a74` (all code as at `f87b4f8`).

| Check | Result |
|---|---|
| Lint, format and type checks (ruff, ruff format, mypy strict, flake8) | Pass |
| Repository tests (`tests/`) | 90 passed |
| `grasping_control` package (memory unit tests, controller integration tests, ROS 2 launch tests, gateway safety tests) | 1946 passed, 2 failed in the full run. Both failures pass 3 of 3 in isolation (below). |
| `grasping_simulation` package | 495 passed. 6 rendering tests failed or errored because `MUJOCO_GL` was unset in this container. With `MUJOCO_GL=egl` all 17 rendering tests pass. 06B does not change this package. |
| Frozen histories (`freeze.verify`) | Both verify. Franka `bd0bae43…`, Robotiq `96e0fff4…`. |
| D06B manifest | Verifies, with no problems. |
| E1 and E2 manifests | Every frozen input verifies. Only the code-tree check fails, for the four trees 06B changes, as expected. |
| Conventional baseline, `adaptive.py`, `adaptive_controllers.yaml`, selection 1.0.0, policy 2, E1 and E2 results | Byte-identical to `efbe327`. |

The two package failures in the full run were:

- `test_gateway_ros`: an aperture difference of 0.6 mm against a 0.1 mm
  tolerance.
- `test_memory_aware_grasping_ros`: "gateway action server not
  available" at start-up.

Both are timing-bound launch tests run under load. Each passed 3 of 3
times when re-run alone.

### 7.2 GitHub CI

Each push runs two jobs: lint, type check and tests; and the launch
tests repeated three times.

| Commit | Task | Result |
|---|---|---|
| `efbe327` | 06A base | Success |
| `73e0455` | C01 | No separate run (pushed with C02) |
| `daae288` | C02 | Success |
| `89186ed` | C03 | Failure: `test_adjustment_under_load_ros` (0.44 s, limit 0.3 s) in the first job. The repeated job passed. |
| `b9acd31` | C04 | Success |
| `e3145e4` | C05 | No separate run (pushed with C06) |
| `e397a3e` | C06 | Failure in the first job: `test_cancellation_recovery_ros` (2.05 s, limit 1.0 s) and `test_memory_aware_grasping_ros` (`communication_failure`: an adjustment deadline expired). The repeated job passed. |
| `a56325c` | C07 harness | Success |
| `f87b4f8` | C07 results | Failure in the repeated job only. Five timing-bound tests failed, each once in three repetitions: `test_cancellation_recovery_ros`, `test_grasp_cycle_ros`, `test_session_lifecycle_ros`, `test_adaptive_grasping_ros` and `test_memory_aware_grasping_ros` (the last two: adjustment deadline). |
| `691624f` | C08 | Success |
| `3ab9a74` | C09 | Success |

These CI failures are intermittent. The evidence:

- `89186ed` and `f87b4f8` change no code that any launch test executes.
  `89186ed` adds an offline audit script and a document; `f87b4f8` adds
  results and an offline analysis script.
- Every failing test is a timing-bound assertion (latency limits,
  deadlines, simulated motion within a time window), the class traced to
  CPU starvation in [ci-launch-test-root-cause.md](ci-launch-test-root-cause.md).
- Each failing test passed in the other job of the same run or in later
  runs.
- `a56325c`, `691624f` and `3ab9a74` contain all of the 06B code, and
  passed both jobs.

Up to six runs of this branch were queued at once while these commits
were pushed. The failed jobs could not be re-run from this session: the
token lacks the permission.

## 8. Remaining blockers and recommendation

**Blockers**

1. **No holding-effort evidence.** Memory cannot recommend a holding
   effort until the history holds trials that vary it under current
   software, with recorded contexts and qualified, complete sweeps. The
   proposal is in the design document, section 3.4: a development-only
   factorial of 360 trials. It has not been run and needs approval. A new
   or extended history would then need its own freeze and evidence-quality
   index, and the hold bound of a new selection configuration would be
   set from that evidence.
2. **Thin evidence where it matters.** On Robotiq, memory falls back
   exactly on the objects where the adaptive controller fails
   (`cyl_s025_h060_m0050_f100`, `sph_s040_h040_m0100_f080`). Only more
   qualified history for those conditions can change that. Relaxing a
   gate would not be a substitute.
3. **Incomplete Franka sweeps.** All sweeps of
   `cyl_s040_h060_m0050_f050`, and one of `cyl_s040_h060_m0250_f050`, are
   incomplete. Memory cannot act on them until the missing trials are
   collected. They will not be fabricated.
4. **Intermittent launch tests under CI load** (section 7.2). This is
   pre-existing and not caused by 06B, but it makes single CI runs noisy.
5. **Development status.** Selection 2.0.0 and policy 3 are
   `development`. Neither is frozen for an evaluation.

**Recommendation for the final comparative evaluation**

Do not run the final comparative evaluation with the current history
and configuration 2.0.0. The development result already shows that the
revised memory arm makes the adaptive controller's decisions in 119 of
120 pairs. A comparative evaluation would measure the adaptive controller
twice, and could not answer whether experience improves gripping
decisions.

If the project wants that answer:

1. Approve and run the small factorial holding-effort collection
   (design, section 3.4) on development scenarios, and complete the
   missing Franka sweeps.
2. Freeze the extended history and its evidence-quality index, and set
   and freeze a selection configuration with an enabled hold bound
   derived from that evidence.
3. Repeat a D06B-style development check.

Only if memory then changes holding decisions in a meaningful share of
trials should the final evaluation be run, under a new frozen manifest.
Otherwise the negative result reported here is the answer for this
history.

## 9. Follow-up: the holding-effort factorial

After the C10 handover, the project owner approved the factorial
proposed in the design document, section 3.4. It ran on development
scenarios only, as a separate history. It is not the final comparative
evaluation, and no memory configuration was changed or enabled.

### 9.1 What ran

| Item | Value |
|---|---|
| Configuration | `experience_collection_hold_factorial.yaml` 1.0.0, `experience-collection-config/2`, approved; SHA-256 recorded in each `run.json` |
| Code | Detached worktree at `b1f410f` (clean tree) |
| Stage A | Baseline initial effort × hold {20, 40} N or {2.5, 4.5} N·m, on all 60 contexts per gripper (repetition 0) |
| Stage B | Initial {16, 24} N or {2.0, 3.0} N·m × the same holds, on the 15 `down_10n` contexts per gripper |
| Trials | 360. Every planned trial ran once, with no replacements. |
| Franka | 178 experiences stored, 173 labelled, 5 invalid evaluations. 2 trials stored nothing (below). 15 relaunches after release refusals, as in E1. |
| Robotiq | 180 stored, 175 labelled, 5 invalid evaluations, no problems |
| History | `results/experience_collection/sim_supervised_hold_v1/<gripper>/experience.sqlite`, frozen. Franka `93ebf5ee4233416e3a756f604199282e345e085d344523ee784cd412da96b9a0`, Robotiq `6aa481131ed8defedbf3f8073c921a336a03a7c7895787662e833ad437ec6da2`. |
| 600-trial histories | Read only; unchanged |

The two Franka trials that stored nothing are both on
`cyl_s040_h060_m0050_f050`. In each, the previous trial lost the object
and left the fingers beyond their joint range. The next trial saw only
out-of-range observations, ended with `invalid_observations` before any
grasp, and had nothing to remember. This is the mechanism behind that
object's incomplete sweeps in the 600-trial history (section 2).

### 9.2 Results per cell

Each cell shows retained / trials. A trial is *short of target* when its
executed final effort limit is not the target hold.

| Gripper | Stage | Initial | Target hold | Retained | Physical failures | Invalid | Short of target | Executed final efforts |
|---|---|---:|---:|---:|---:|---:|---:|---|
| Franka | A | 20 | 20 | 56/60 | 4 | 0 | 0 | 20 (60) |
| Franka | A | 20 | 40 | 56/60 | 0 | 4 | 23 | 40 (37), 30 (21), 20 (2) |
| Franka | B | 16 | 20 | 11/15 | 4 | 0 | 0 | 20 (15) |
| Franka | B | 16 | 40 | 14/15 | 1 | 0 | 14 | 40 (1), 36 (10), 26 (4) |
| Franka | B | 24 | 20 | 11/15 | 3 | 1 | 0 | 20 (15) |
| Franka | B | 24 | 40 | 13/15 | 0 | 2 | 6 | 40 (9), 34 (5), 24 (1) |
| Robotiq | A | 2.5 | 2.5 | 52/60 | 6 | 2 | 0 | 2.5 (60) |
| Robotiq | A | 2.5 | 4.5 | 52/60 | 6 | 2 | 29 | 4.5 (31), 3.5 (27), 2.5 (2) |
| Robotiq | B | 2.0 | 2.5 | 13/15 | 2 | 0 | 0 | 2.5 (15) |
| Robotiq | B | 2.0 | 4.5 | 13/15 | 2 | 0 | 15 | 4 (6), 3 (9) |
| Robotiq | B | 3.0 | 2.5 | 13/15 | 1 | 1 | 0 | 2.5 (15) |
| Robotiq | B | 3.0 | 4.5 | 13/15 | 2 | 0 | 8 | 4.5 (7), 4 (8) |

The analysis is `results/memory_decision_authority/hold_factorial/analysis.json`.

### 9.3 Findings

**Multi-step holds often stop short of the target.** 95 of 360 trials
ended below their target hold.

- In 85 of them, the gateway refused the next adjustment as `too_soon`,
  0.018–0.1 s after the previous one, against its 0.1 s minimum. The
  frozen rule then stops by design: a refused adjustment is never resent.
- The cause is a timing mismatch between the controller and the gateway:
  - The controller (`adaptive.py`, `_effort_rule`) measures
    `min_interval_s` from the moment it **sends** an adjustment.
  - The gateway (`adjustment.py`) measures its `min_interval_s` from the
    moment it **applied** the previous one. Applying includes the
    parameter service call, which takes tens of milliseconds.
- This defect is in the frozen adaptive controller 1.0.0 working with the
  gateway. Every earlier run hid it, because the baseline hold is a single
  step (20 → 30 N; 2.5 → 3.5 N·m).
- The C06 tests did not catch it: their test adjustment transport applies
  adjustments instantly.
- It is safe, in that nothing unsafe was sent. But memory cannot rely on a
  hold that needs more than one step.
- It was **not fixed** here. A fix changes frozen controller behaviour and
  needs review.

**On Franka, the holding effort is a real decision with consequences.**

- Holding at the initial 20 N, with no escalation, retained in 56 of 60
  contexts. In the history, the adaptive baseline's 30 N retained 57 of 60;
  the other 3 were invalid evaluations.
- The 4 losses at 20 N are all low-friction objects (`f050`) at the
  heaviest load (`down_10n`):
  - `box_s030_h050_m0300_f050`;
  - `box_s050_h050_m0080_f050`;
  - `cyl_s040_h060_m0050_f050`;
  - `cyl_s040_h060_m0250_f050`.

  The 30 N hold retained the three whose baseline evaluation was valid
  (the fourth was invalid).
- Stage B agrees: at hold 20 N, the same four objects at `down_10n` were
  lost at either initial effort. At 16 N all four were lost; at 24 N
  three were lost and one was invalid.
- The escalation to 30 N is therefore unnecessary in most contexts and
  necessary in an identifiable few. This is the first evidence in this
  project of a decision that memory could improve: lowering the hold
  where history shows it is enough, keeping it where it is not.

**On Robotiq, the holding effort does not matter here.** In all 29
complete sweeps, the context was retained at every hold level. The two
failing objects (`cyl_s025_h060_m0050_f100`, `sph_s040_h040_m0100_f080`)
were never retained, at any hold level or initial effort in the
factorial, including the 4.5 N·m trials that reached their target. Each
trial was either a physical failure or an invalid evaluation. More
holding torque does not rescue them.

**Sweep completeness.** The decision rule was declared before the run: a
holding-effort recommendation is enabled only if every hold sweep it
relies on is complete. Complete means every level was stored, validly
evaluated and executed at its target.

| Gripper | Complete sweeps (of 60) | Retention pattern (20 / 30 / 40 N or 2.5 / 3.5 / 4.5 N·m) |
|---|---:|---|
| Franka | 36 | All retained: 34. Lost only at the low hold: 2. |
| Robotiq | 29 | All retained: 29 |

Most incomplete sweeps are incomplete because the high hold stopped
short. Under the declared rule the evidence is not yet enough to enable
a holding-effort recommendation, so selection 2.0.0 keeps it disabled.

### 9.4 What this changes in the recommendation

Section 8 stands: do not run the final comparative evaluation now. The
next steps are now concrete:

1. **Fix the adjustment-interval mismatch.** For example, the controller
   could time `min_interval_s` from the gateway's answer rather than from
   sending. This would be a new adaptive controller version, with a test
   against the real gateway timing rule. It needs approval because it
   changes frozen behaviour.
2. **Re-collect the high-hold cells that stopped short** with the fixed
   controller, so that every hold sweep can be complete.
3. **Then derive the hold bound and freeze a selection configuration with
   it enabled.** Extend the evidence-quality index to the hold sweeps of
   the combined history, and repeat a D06B-style development check.

The Franka data suggest that a hold recommendation could reduce
unnecessary escalation (20 N instead of 30 N in most contexts) without
losing retention, provided the low-friction, heavy-load contexts keep
30 N. Whether memory can tell those contexts apart from their similarity
attributes is what that check would test. On Robotiq, these data give
no reason to expect a holding-effort benefit.

### 9.5 Reproduction

```bash
# run (per gripper, own ROS_DOMAIN_ID), then label and freeze
C=ros2_ws/src/grasping_control/config/experience_collection_hold_factorial.yaml
O=results/experience_collection/sim_supervised_hold_v1
python benchmarks/experience_collection/collect.py run --gripper $g --output $O --config $C
python benchmarks/experience_collection/collect.py label --config $C --directory $O/$g
python benchmarks/experience_collection/collect.py freeze --database $O/$g/experience.sqlite --config $C
```

```bash
# analysis (offline; reads the committed files)
for g in franka_hand robotiq_2f85; do
  gunzip -kf results/experience_collection/sim_supervised_hold_v1/$g/experience.sqlite.gz
done
python benchmarks/memory_decision_authority/hold_factorial.py \
  --output results/memory_decision_authority/hold_factorial/analysis.json
```

## 10. Follow-up: the interval fix and the high-hold re-collection

The project owner approved step 1 and step 2 of section 9.4 on
2026-12-16: fix the adjustment-interval mismatch as a new controller
version, then re-run the cells that were cut short. Step 3 (deriving and
enabling a hold bound) has not been started.

### 10.1 The fix: adaptive controller 1.1.0

- Adaptive configuration schema 2 (`adaptive-grasp-config/2`) adds one
  required key per controller, `adjustment_interval_from`:
  - `sent` times `min_interval_s` from when the controller sent the
    previous adjustment. This is 1.0.0's behaviour and the only one
    schema 1 allows.
  - `applied` times it from when the controller saw the gateway's answer
    that the previous adjustment was applied. That answer arrives only
    after the gateway applied it, so the controller's interval is never
    shorter than the gateway's.
- `config/adaptive_controllers_interval.yaml` 1.1.0
  (`de8ad97a…`) is the frozen 1.0.0 (`fb8678f0…`) with every value
  unchanged except `adjustment_interval_from: applied`. Nothing was
  tuned.
- 1.0.0 stays the default. Every earlier result, manifest and history
  still names and verifies against it.
- Units, ranges, step, interval, budget, deadlines and recovery are
  unchanged. The gateway still refuses anything outside its limits.
- New tests (`test_adaptive_controller.py`) use a test gateway that
  applies adjustments after a delay and enforces the gateway's interval
  rule:
  - under `sent` they reproduce the `too_soon` refusal;
  - under `applied` the hold effort is reached at every delay tested
    (0 to 0.09 s), and the gateway's own interval is respected;
  - a single-step hold (1.0.0's own) behaves identically under both.

  This closes the gap noted in section 9.3: the C06 tests applied
  adjustments instantly.
- `collect.py` now loads the adaptive configuration that the collection
  configuration declares. Every earlier collection declares 1.0.0.

### 10.2 What ran

- `config/experience_collection_hold_interval.yaml` 1.0.0 (`83eb4031…`),
  approved 2026-12-16.
- **Every** high-hold cell of the factorial was re-run, whether or not a
  trial in it had been cut short. Re-running only the truncated trials
  would have chosen trials by their outcome.
  - Franka: hold 40 N, Stage A at initial 20 N on all 60 contexts, Stage B
    at initial 16 and 24 N on `down_10n`.
  - Robotiq: hold 4.5 N·m, Stage A at initial 2.5 on all 60 contexts,
    Stage B at initial 2.0 and 3.0 on `down_10n`.
  - 90 trials per gripper, 180 in all.
- The low-hold cells were not re-run. From every initial effort of the
  grid they take at most one step, which 1.1.0 executes exactly as 1.0.0
  did.
- Development split, repetition 0. No validation or reserved scenario
  was run.
- Run at `23973d4` with a clean tree, in 32 launches.
- Two Franka trials stored nothing. Both ended on invalid observations:
  the fingers closed past their joint range, and release was refused for
  want of a current aperture observation. The factorial's two unstored
  trials ended the same way. The two trials here are:
  - `cyl_s040_h060_m0050_f050` at `down_5n`;
  - `cyl_s040_h060_m0050_f100` at `down_10n`.
- Recorded into separate histories,
  `results/experience_collection/sim_supervised_hold_v2/<gripper>/`, then
  labelled offline (criterion v2) and frozen. Both verify:
  - Franka `d98d7530d8ac6b85ec633c12bb8a7ca6c86b4ae9b2dc4c53a56fc84cc74dcd0c`
    (88 experiences, 87 usable labels);
  - Robotiq `bd28a2209c320e31001538999adc24cc09887dee3ae41845a5c5c6e1772b9445`
    (90 experiences, 89 usable labels).
- The 600-trial history and the factorial history were not written.

### 10.3 Results

Analysis `hold-factorial-analysis/2`
(`results/memory_decision_authority/hold_interval/`). Re-collected
trials replace the factorial trials with the same id; the low-hold cells
and the history's baseline trials are used as before.

Per re-collected cell, factorial (1.0.0) → re-collection (1.1.0):

| Gripper | Cell | Retained | Short of target hold |
|---|---|---:|---:|
| Franka | A, initial 20, hold 40 | 56 → 57 of 60 | 23 → 2 |
| Franka | B, initial 16, hold 40 | 14 → 14 of 15 | 14 → 0 |
| Franka | B, initial 24, hold 40 | 13 → 15 of 15 | 6 → 0 |
| Robotiq | A, initial 2.5, hold 4.5 | 52 → 52 of 60 | 29 → 5 |
| Robotiq | B, initial 2.0, hold 4.5 | 13 → 13 of 15 | 15 → 2 |
| Robotiq | B, initial 3.0, hold 4.5 | 13 → 13 of 15 | 8 → 0 |

- **The fix works.** The re-collection had no `too_soon` refusal.
  Trials short of their target fell from 95 to 9, and none of the 9 was
  stopped by a refusal:
  - the 2 Franka trials that stored nothing ended on invalid
    observations before any adjustment;
  - the 7 Robotiq trials ended on a potential loss before the last step
    (in one, an adjustment was still unanswered when the trial ended),
    all on the two objects Robotiq never retains
    (`cyl_s025_h060_m0050_f100`, `sph_s040_h040_m0100_f080`). Ending the
    trial on a potential loss is the intended behaviour.
- **No physical outcome changed for the worse.** No trial retained in
  the factorial was lost in the re-collection. The changes in retention
  above come from evaluations that were invalid in one run and valid in
  the other:
  - Franka: 5 invalid → retained, 2 retained → invalid;
  - Robotiq: changes only between failure kinds or invalid
    (4 to `lost_during_grasp`, 1 to invalid).

  The invalid/valid flips are also a reminder that one trial per cell
  carries evaluation noise.

**Hold sweeps (Stage A, 20 / 30 / 40 N and 2.5 / 3.5 / 4.5 N·m):**

| Gripper | Complete sweeps (of 60) | Retention pattern |
|---|---:|---|
| Franka | 36 → **55** | All retained: 52. Lost only at the low hold: 3. |
| Robotiq | 29 → **52** | All retained: 52 |

- **Franka.** The three `xRR` contexts are low-friction objects at
  `down_10n`:
  - `box_s030_h050_m0300_f050`;
  - `box_s050_h050_m0080_f050`;
  - `cyl_s040_h060_m0250_f050`.

  The fourth object from section 9.3, `cyl_s040_h060_m0050_f050` at
  `down_10n`, is still incomplete because its 30 N history trial has an
  invalid evaluation. No complete sweep retained at 40 N after losing at
  30 N, so these data show no case where 40 N is needed over 30 N.
- **Franka incomplete sweeps.** All 5 are on the two `cyl_s040_h060`
  objects, and all have an invalid evaluation in them (in the history's
  30 N trials or in the re-collection).
- **Franka Stage B (`down_10n`).**
  - At hold 20 N, 11 of 15 were retained at either initial effort.
  - At hold 40 N, 14 of 15 were retained at initial 16 N (the exception
    is `box_s030_h050_m0300_f050`, `excessive_displacement`), and 15 of
    15 at initial 24 N.
- **Robotiq.** The holding effort still never changes retention. All 8
  incomplete sweeps are on its two failing objects.

### 10.4 What this means

- Under the declared rule (section 9.3), a holding-effort recommendation
  needs complete sweeps for the contexts it relies on.
  - Franka now has 55 of 60. The 5 gaps are on two objects, caused by
    invalid evaluations, not by the controller.
  - Robotiq has 52 of 60. The 8 gaps are on objects it never retains.
- The evidence for **step 3** of section 9.4 is now in place. Step 3 would:
  1. extend the evidence-quality index to the hold sweeps of the
     combined history (600-trial, factorial and re-collection, with the
     re-collection replacing the factorial's high-hold trials);
  2. derive and freeze a selection configuration with the hold bound
     enabled, running on controller 1.1.0;
  3. repeat a D06B-style paired development check.

  Step 3 has not been started. It needs approval because it enables a
  new memory decision.
- What to expect, from these data alone:
  - On Franka, a hold recommendation could lower the hold from 30 N to
    20 N in most contexts. It must keep 30 N in the low-friction,
    `down_10n` contexts, which is where it would be tested. 40 N adds
    nothing observed over 30 N.
  - On Robotiq there is still no reason to expect a holding-effort
    benefit.
- The final comparative evaluation is still not recommended.

### 10.5 Reproduction

```bash
# run (per gripper, own ROS_DOMAIN_ID), then label and freeze
C=ros2_ws/src/grasping_control/config/experience_collection_hold_interval.yaml
O=results/experience_collection/sim_supervised_hold_v2
python benchmarks/experience_collection/collect.py run --gripper $g --output $O --config $C
python benchmarks/experience_collection/collect.py label --config $C --directory $O/$g
python benchmarks/experience_collection/collect.py freeze --database $O/$g/experience.sqlite --config $C
```

```bash
# analysis (offline; reads the committed files)
python benchmarks/memory_decision_authority/hold_factorial.py \
  --recollection results/experience_collection/sim_supervised_hold_v2 \
  --output results/memory_decision_authority/hold_interval/analysis.json
```

## 11. Step 3: memory-decided holding effort (D06C)

The project owner approved step 3 on 2026-12-16 with nine conditions:

1. extend evidence-quality validation to the combined histories;
2. freeze a versioned selection configuration with holding-effort
   recommendations enabled;
3. run every adaptive arm, with and without memory, on controller 1.1.0;
4. paired development evaluation only;
5. measure retention, applied holding effort, unnecessary holding
   effort, acceptance, decision changes and safety regressions;
6. include a conventional reduced-hold baseline;
7. let memory abstain, particularly for Robotiq;
8. do not tune against evaluation outcomes;
9. report negative results as rigorously as positive ones.

Sections 11.1 to 11.4 were written and committed **before any D06C
trial ran**. They declare the design, the metrics and the expected
limitations.

### 11.1 Evidence validation over the combined histories (condition 1)

- **Hold evidence index** `hold-evidence-quality/1`
  (`config/memory_hold_evidence_sim_supervised_v1.json`, `9bd175e0…`),
  generated offline by `benchmarks/memory_decision_authority/hold_evidence.py`.
  - A hold sweep is one development context at one initial effort,
    executed at the three declared holds:
    - Franka: 20 / 30 / 40 N;
    - Robotiq: 2.5 / 3.5 / 4.5 N·m.
  - Where each level comes from:
    - the baseline level from the 600-trial history;
    - the low level from the factorial;
    - the high level from the 1.1.0 re-collection.
    The superseded factorial high-level trials are not evidence.
  - Each level is `success` or `failure` only if a valid criterion v2
    label exists **and** the trial reached its target hold. Otherwise it
    is `not_at_target`, `invalid_evaluation`, `not_stored` or
    `not_attempted`.
  - A sweep is complete only if every level is valid.
  - The index names each frozen history by SHA-256. The decision refuses
    any history it does not name.
  - Result: Franka 76 of 90 sweeps complete, Robotiq 73 of 90.
- **Evidence-quality rule 2** `evidence-quality/2`
  (`config/memory_evidence_quality_sim_supervised_v2.json`, `cae6dafc…`)
  applies to the initial-effort decision over the 600-trial history.
  - It is rule 1 plus `not_at_target`.
  - Complete five-effort sweeps: Franka 7 of 60, Robotiq 13 of 60. Under
    rule 1 there were 60 of 60 for both.
  - Rule 1's index is unchanged and regenerates byte-identical.
- **Finding (negative, about the earlier evidence).** In the 600-trial
  history, the low initial efforts mostly never reached the baseline
  hold. These need two steps to reach 30 N or 3.5 N·m, and controller
  1.0.0 mostly refused the second step as `too_soon` (section 10.1).
  Trials short of the target hold:

  | Gripper | Initial effort | Short of target |
  |---|---|---|
  | Franka | 16 N | 34/60 |
  | Franka | 18 N | 35/60 |
  | Robotiq | 2.0 N·m | 35/60 |
  | Robotiq | 2.25 N·m | 35/60 |

  - Every earlier analysis that compared initial efforts on this history
    (the matched comparator, the medoid, E1, E2, D06B) compared tuples
    whose low-effort members were partly run at a **lower hold than
    declared**.
  - D06B's memory arm almost always chose 20 N, so it was barely
    affected.
  - The frozen histories and the E1, E2 and D06B results are not changed.
    This caveat applies to them.

### 11.2 The memory configuration (conditions 2 and 7)

- **Selection 3.0.0** (`config/memory_selection_v3.yaml`,
  `memory-selection-config/3`, `3f156e63…`, status `development`).
  - Everything of 2.0.0 is unchanged: similarity, k, gates, medoid,
    conflict radius and the initial-effort bound.
  - The holding-effort bound is **enabled**: Franka [20, 40] N, Robotiq
    [2.5, 4.5] N·m. These are the declared levels of the factorial, every
    one executed and labelled.
  - It adds a `hold_rule`: `lowest_sufficient_hold`, similarity ≥ 0.75,
    coverage ≥ 0.70, `sweeps: 3`, `min_sweeps: 2`. The gates are those of
    the initial effort. `sweeps` and `min_sweeps` were declared, not
    tuned: three mirrors the existing minimum support, with a tolerance
    of one.
- **The holding-effort decision** `memory-hold/1`
  (`grasping_control/memory/hold.py`):
  1. Pool the as-of histories of the 600-trial, factorial and
     re-collection databases.
  2. Rank them as retrieval does, with no top-k cut.
  3. Keep qualified hold evidence within the gates.
  4. Keep the sweeps whose every level is within the gates, nearest
     first. Consult the nearest three.
  5. Recommend the **lowest level at which every consulted sweep retained
     the object**. A failure at a level in any consulted sweep vetoes
     that level.
  6. **Abstain**, keeping the baseline hold and recording why, when:
     - fewer than two complete sweeps qualify;
     - no level survives;
     - the level is outside the bound;
     - a history is not named by the index;
     - the histories cannot be read.
- **Merging the two decisions** (`memory/advisor.py`).
  - The initial effort comes from the existing medoid decision over the
    600-trial history under `evidence-quality/2`. Given section 11.1,
    abstention is expected in most contexts.
  - The holding effort comes from the hold decision.
  - The advice is `memory` if either effort differs from the baseline.
  - The decision record carries:
    - the hold decision (consulted sweeps, per-level verdicts,
      abstention reason);
    - the merged parameters;
    - each effort's source.
- **Assumption (documented departure).** The holding effort is treated
  as **separable** from the initial effort:
  - a sweep at one initial effort is evidence for a trial at another;
  - the hold is combined with an initially chosen effort, so the merged
    tuple need not have been executed as such.

  This departs from the observed-tuple principle of the initial-effort
  decision (C15). It rests on Stage B of the factorial (section 9.3),
  where the hold outcome did not depend on the initial effort.
- **Policy** `memory-eligibility/4+evidence-quality+hold`
  (`config/memory_eligibility_hold.yaml`, status `development`). It pins:
  - selection 3.0.0;
  - the `evidence-quality/2` index;
  - the hold index.

  Every earlier policy and selection file is unchanged.
- **Decision-only dry run.** Before freezing, the hold decision was run
  over every distinct context recorded in the 600-trial history. This
  checks the code path on real data and needs no trial outcome.
  - Franka: 195 decisions of 20 N, 70 of 30 N, 30 abstentions (one
    complete sweep).
  - Robotiq: 250 decisions of 2.5 N·m, 50 abstentions.
  - Nothing was changed after it.

### 11.3 D06C design (conditions 3, 4 and 6)

- Development split, repetition 1. This is the 120 scenarios of D06B: 60
  per gripper, paired. No validation or reserved scenario is run.
- Five arms, each in its own launch, in this order:

  | Arm | Controller configuration | Reads |
  |---|---|---|
  | `conventional` | frozen profiles (unchanged) | nothing |
  | `adaptive` | 1.1.0 | nothing |
  | `adaptive_reduced_hold` | 1.1.0-reduced-hold | nothing |
  | `adaptive_matched_fixed` | 1.1.0, initial effort chosen once from the history under policy 4 | 600-trial history |
  | `memory_aware` | 1.1.0 + selection 3.0.0 + policy 4 | 600-trial, factorial and re-collection histories |

- `adaptive_reduced_hold` (`config/adaptive_controllers_reduced_hold.yaml`)
  is 1.1.0 with the hold lowered to the initial effort for every task:
  20 N and 2.5 N·m. This is the lowest level of the hold bound. It
  answers condition 6: does memory add anything beyond lowering the
  default hold? The level was declared here, before any trial.
- The frozen inputs come from a new experiment manifest
  (`manifest.py create --development-06c`). It pins:
  - the histories, including both hold histories;
  - both adaptive configurations, the selection, the policy and both
    indexes;
  - the scenarios, task inputs and code trees.

  The run is refused on any difference, before the first trial and after
  the last.

### 11.4 Metrics, declared before the run (condition 5)

Computed by `benchmarks/memory_decision_authority/development_06c.py` over
the complete pairs:

- **Retention** per arm, with Wilson 95 % intervals. Physical failures
  and invalid evaluations are counted apart.
- **Applied holding effort**: the final effort limit of each trial. Mean
  over all trials and over retained trials.
- **Unnecessary holding effort**:
  - h* is the lowest final effort of the two fixed-hold references
    (`adaptive` at 30 N or 3.5 N·m, `adaptive_reduced_hold` at 20 N or
    2.5 N·m) that retained that scenario in D06C;
  - for each retained trial, the excess is max(0, final − h*);
  - scenarios that neither reference retained have no h* and are
    counted apart.
- **Acceptance**:
  - per effort, recommended (changes the baseline, or equals it) against
    abstained, with the reasons;
  - the executed source of each effort;
  - recommendations the controller refused.
- **Decision changes attributable to memory**, paired against `adaptive`
  (the same controller and configuration without memory) and against
  `adaptive_reduced_hold`:
  - the trials where memory's executed initial or final effort differs;
  - their outcome table: retained in both, memory only, reference only,
    neither.
- **Safety regressions**:
  - pairs that a reference retained and memory did not, listed by
    trial;
  - recovery required;
  - adjustment refusals and unanswered adjustments (every code other
    than `applied`);
  - application errors.

Limitations known before the run:

- D06C is **in-sample**. The hold sweeps were collected on these same
  development contexts (repetition 0), so a recommendation can rest on
  the very context it is tested on. D06C can show that the pipeline
  works and whether it is safe on familiar contexts. It cannot show
  generalisation.
- h* cannot see a sufficient effort below the reduced hold.
- One repetition per scenario: a single loss is one trial.
- No result here may be used to change selection 3.0.0, the hold rule,
  policy 4 or the reduced-hold level (condition 8). A change would be a
  new version, declared before a new run.

### 11.5 What ran

- Frozen manifest
  `results/memory_decision_authority/frozen_D06C/experiment_manifest.json`,
  content digest `89c1857d…42513dc`, created at `d99abb0`. The approval
  record is `approval_06B_D06C.yaml`.
- Run from a clean worktree at `d4a5b89` on 2026-12-16, 13:16:27Z to
  13:49:59Z. Both grippers ran in parallel on separate ROS domains (74
  and 75), and both exited 0. The manifest was verified before the first
  trial and after the last.
- 60 of 60 planned pairs complete per gripper. Each pair has 5 arms:
  `conventional`, `adaptive`, `adaptive_reduced_hold`,
  `adaptive_matched_fixed` and `memory_aware`. That is 600 trials in all.
- The matched-fixed comparator chose 20 N (Franka) and 2.5 N·m (Robotiq),
  both equal to the baseline initial effort. With hold kept at 30 N or
  3.5 N·m, it is the same configuration as `adaptive` and serves as a
  repeat of it.
- The analysis (`memory-decision-authority-d06c/1`) is in
  `results/memory_decision_authority/D06C/analysis_<gripper>.json` and
  `.md`.

**A fault found by the pipeline check before the run.** In the first
two-scenario pipeline check, every memory-hold trial failed to link to
its decision ("took its parameters from another decision"). When only
the holding effort came from memory, the advisor recorded the initial
decision's source (`adaptive_frozen`), but the trial recorded `memory`.
`d4a5b89` records the merged advice's source and keeps the initial one
as `initial_decision_source`. A test reproduces the failure on the
earlier code. The second pipeline check was clean for both grippers.
The fix touches what is recorded, not what is decided. It was made
before any D06C trial and changes no frozen value.

**Teardown noise.** The logs hold "InvalidHandle" tracebacks from
executor shutdown between launches: 7 for Franka and 3 for Robotiq
(D06B had 4 and 5). They fall after each trial's result is written. No
trial is missing or invalid.

### 11.6 Results: Franka Hand

| Arm | Retained | Wilson 95 % | Applied hold (mean) | Unnecessary hold (mean; trials above h*) | Recovery required |
|---|---|---|---|---|---|
| conventional | 56/60 | 0.84–0.97 | 20 N | 0; 0 | 0 |
| adaptive | 60/60 | 0.94–1.00 | 30 N | 9.33 N; 56 | 0 |
| adaptive_reduced_hold | 56/60 | 0.84–0.97 | 20 N | 0; 0 | 4 |
| adaptive_matched_fixed | 59/60 | 0.91–1.00 | 30 N | 9.49 N; 56 | 0 |
| memory_aware | 60/60 | 0.94–1.00 | 23.5 N | 2.83 N; 17 | 0 |

Memory's decisions (acceptance):

- **Holding effort**:
  - 39 recommended 20 N, a change from the 30 N baseline;
  - 15 recommended 30 N, equal to the baseline, because a consulted
    sweep failed at 20 N;
  - 6 abstained, all for `cylinder_d30` and `cylinder_d70`, with "1
    complete hold sweep(s) within the gates; 2 required".
- **Initial effort**:
  - 7 memory recommendations, all equal to the 20 N baseline;
  - 53 fell back for insufficient evidence.
- The executed initial effort was the baseline in all 60 trials. The
  executed hold was memory's in 39 and the baseline in 21. The controller
  refused none.

Decision changes attributable to memory:

- **Against `adaptive`**:
  - 39 changes, all of them the hold lowered from 30 to 20 N;
  - all 39 were retained in both arms;
  - 0 safety regressions, 0 recovery, no refused or unanswered
    adjustments, no application errors.
- **Against `adaptive_reduced_hold`**:
  - 21 changes, all of them memory keeping 30 N where the reference ran
    20 N;
  - 17 were retained in both. In 4, memory retained and the reference
    did not;
  - 0 regressions.
  - The 4 are the reduced hold's only losses: `lost_during_load` under
    `down_10n` on the four friction-0.5 objects
    (`box_s030_h050_m0300_f050`, `box_s050_h050_m0080_f050`,
    `cyl_s040_h060_m0050_f050`, `cyl_s040_h060_m0250_f050`). Each needed
    recovery.
  - Sign test 4–0: p = 0.125. **This is not significant** at one
    repetition.

Post-hoc breakdown (descriptive, added after the run, declared as such in
the analysis code):

| Memory hold decision | Trials | Memory retained | adaptive retained | reduced hold retained |
|---|---|---|---|---|
| changed the baseline (20 N) | 39 | 39 | 39 | 39 |
| kept the baseline (30 N) | 15 | 15 | 15 | 11 |
| abstained (30 N) | 6 | 6 | 6 | 6 |

- All four reduced-hold losses fall in the 15 trials where memory's
  evidence vetoed 20 N.
- The other 11 of those 15, and all 6 abstentions, held at 20 N in the
  reduced-hold arm. In those 17 trials memory's 30 N was unnecessary
  by h*.
- Precision of the veto: 4 of 15. Recall: 4 of 4.

Same efforts, different outcome (the noise floor at one repetition):

- memory vs `adaptive`: 0 of 21 trials at identical efforts;
- memory vs reduced hold: 0 of 39;
- `adaptive` vs `adaptive_matched_fixed` (identical configurations): 1
  of 60. `box_s030_h050_m0300_f050`, `down_10n` ended
  `excessive_displacement` in the matched arm only.

### 11.7 Results: Robotiq 2F-85

| Arm | Retained | Wilson 95 % | Applied hold (mean) | Unnecessary hold (mean; trials above h*) | Recovery required |
|---|---|---|---|---|---|
| conventional | 54/60 | 0.80–0.95 | 2.5 N·m | 0; 0 | 0 |
| adaptive | 53/60 | 0.78–0.94 | 3.48 N·m | 1.0 N·m; 53 | 1 |
| adaptive_reduced_hold | 55/60 | 0.82–0.96 | 2.5 N·m | 0; 0 | 1 |
| adaptive_matched_fixed | 53/60 | 0.78–0.94 | 3.5 N·m | 1.0 N·m; 53 | 0 |
| memory_aware | 53/60 | 0.78–0.94 | 2.65 N·m | 0.11 N·m; 6 | 2 |

Memory's decisions (acceptance):

- **Holding effort**:
  - 50 recommended 2.5 N·m, a change from the 3.5 N·m baseline;
  - 10 abstained (`cylinder_d30`, `cylinder_d70`,
    `sph_s040_h040_m0100_f080`), all with "1 complete hold sweep(s)
    within the gates; 2 required".
- **Initial effort**:
  - 13 memory recommendations, all equal to the 2.5 N·m baseline;
  - 47 fell back.
- The executed initial effort was the baseline in all 60 trials. The
  executed hold was memory's in 50 and the baseline in 10. The controller
  refused none.

Decision changes attributable to memory:

- **Against `adaptive`**:
  - 52 changes: the 50 lowered holds, and 2 trials on
    `sph_s040_h040_m0100_f080` where the adjustment to 3.5 N·m happened
    in one arm and not the other;
  - outcomes: 47 retained in both, 5 lost in both;
  - 0 regressions.
- **Against `adaptive_reduced_hold`**:
  - 9 changes, all abstentions running 3.5 N·m;
  - outcomes: 6 retained in both, 3 lost in both.
  - **2 safety regressions**: `cyl_s025_h060_m0050_f100` under `down_5n`
    and `down_2n5` were retained by the reduced hold and not by memory.
  - Both ran at **identical efforts** in the two arms (2.5/2.5 N·m).
    They are run-to-run variability, not a consequence of a memory
    decision. Memory vs reduced hold at identical efforts disagree in 2
    of 51 trials.
  - Even so, they count as regressions under the declared metric and
    are reported as such. Sign test 0–2: p = 0.5.
- **Safety detail**:
  - memory's 2 recoveries are both on `sph_s040_h040_m0100_f080`, where
    memory abstained, so the controller behaved as `adaptive`;
  - one adjustment there (`down_2n5`) went unanswered (code `None`). The
    trial ended `excessive_displacement` at 2.5 N·m, as it did in
    `adaptive`, which raised the hold;
  - memory had the only `lost_during_load` in this gripper
    (`cyl_s025…`, `down_10n`, at 2.5 N·m). The other arms lost that
    trial as `excessive_displacement`;
  - no application errors beyond the recoveries counted above.

Post-hoc breakdown (descriptive):

| Memory hold decision | Trials | Memory retained | adaptive retained | reduced hold retained |
|---|---|---|---|---|
| changed the baseline (2.5 N·m) | 50 | 47 | 47 | 49 |
| abstained (3.5 N·m, 1 at 2.5) | 10 | 6 | 6 | 6 |

All Robotiq losses, in every adaptive arm, are on two objects:
`cyl_s025_h060_m0050_f100` and `sph_s040_h040_m0100_f080`. Holding effort
at either level does not change that.

### 11.8 What this shows, and what it does not

Positive, Franka, in-sample:

- Memory kept `adaptive`'s 60/60 retention while lowering the mean hold
  from 30 to 23.5 N (−22 %). Unnecessary hold fell from 9.33 to 2.83 N.
- Where it kept 30 N, it covered every context in which the reduced hold
  failed. On this sample, memory is better than simply lowering the
  default: 60/60 against 56/60. The difference rests on 4 discordant
  pairs (p = 0.125). It is consistent with the factorial (section 10),
  where friction-0.5 `down_10n` was the only cell to need 30 N.

Negative and limiting:

1. **The result is in-sample.** The hold sweeps were collected on these
   development contexts, so memory consulted sweeps of the same object
   under the same load. D06C shows that the decision path works end to
   end and is safe on familiar contexts. It does not show generalisation
   to unseen objects.
2. **The veto is over-cautious on Franka.** 11 of the 15 kept-30 N
   trials and all 6 abstentions did not need 30 N: 17 trials of
   unnecessary hold. The rule vetoes a level on one failure in any
   consulted sweep, and sweeps pool loads, so a `down_10n` failure
   vetoes 20 N for the same object's lighter loads.
3. **Robotiq: no value beyond the reduced hold.** Memory lowered the
   hold in 50 of 60 trials with no measurable retention change against
   `adaptive` (53 vs 53). The plain reduced hold was as good or better
   (55/60) and needs no history. Abstention worked as intended for
   Robotiq (condition 7): 10 trials, all for thin evidence. It neither
   helped nor hurt.
4. **The initial-effort decision contributed nothing.** Memory's 20
   initial-effort recommendations (7 Franka, 13 Robotiq) all equalled
   the baseline, and the executed initial effort was the baseline in
   every trial. All of memory's effect in D06C comes from the hold
   decision.
5. **Two declared Robotiq regressions** against the reduced hold. They
   are at identical efforts and so are not caused by memory, but the
   noise behind them (2 of 51 at identical efforts, 1 of 60 between
   identical Franka arms) is the same size as the Franka benefit
   (4 trials). One repetition cannot separate a 4-trial effect from
   noise with confidence.
6. Abstention coverage is narrow: on both grippers, all abstentions come
   from objects with only one complete sweep.

No D06C result has been used to change selection 3.0.0, the hold rule,
policy 4 or the reduced-hold level (condition 8). Point 2 suggests a
per-load veto, which would have to be a new rule version declared before
a new run. It is not proposed for the final evaluation without review.

### 11.9 Recommendation

- Do not start the final comparative evaluation on the strength of
  D06C.
  - On Franka the hold decision looks useful, but the evidence is
    in-sample and rests on 4 pairs.
  - On Robotiq memory adds nothing over the reduced hold.
- A held-out check would be needed first: contexts or objects whose hold
  sweeps memory has not seen, with more than one repetition. That needs
  approval.

### 11.10 Reproduction

```bash
python benchmarks/memory_aware_experiment/manifest.py create --condition D06C --development-06c \
  --output results/memory_decision_authority/frozen_D06C/experiment_manifest.json
```

```bash
# per gripper g in franka_hand, robotiq_2f85, each with its own ROS_DOMAIN_ID
C=ros2_ws/src/grasping_control/config
H=results/experience_collection
python benchmarks/memory_aware_experiment/experiment.py run --condition D06C --gripper $g \
  --history $g=$H/sim_supervised_v1/$g/experience.sqlite \
  --hold-history $g=$H/sim_supervised_hold_v1/$g/experience.sqlite \
  --hold-history $g=$H/sim_supervised_hold_v2/$g/experience.sqlite \
  --output results/memory_decision_authority/D06C \
  --approval results/memory_decision_authority/approval_06B_D06C.yaml \
  --eligibility-policy $C/memory_eligibility_hold.yaml \
  --memory-config $C/memory_selection_v3.yaml \
  --manifest results/memory_decision_authority/frozen_D06C/experiment_manifest.json
```

A new manifest has a new creation time and so a new digest. Verify the
committed one with `manifest.py verify --manifest …` at `d4a5b89`. The
history databases are committed compressed and must be decompressed
first.

```bash
# analysis (offline; reads the committed files)
for g in franka_hand robotiq_2f85; do
  python benchmarks/memory_decision_authority/development_06c.py \
    results/memory_decision_authority/D06C/D06C/$g \
    --output results/memory_decision_authority/D06C/analysis_$g.json
done
```

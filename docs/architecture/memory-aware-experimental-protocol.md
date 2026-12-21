# Memory-aware grasp controller: experimental protocol

Engineering assignment 05A, task C23. Branch
`engineering/memory-aware-grasp-controller`. Updated in 05B (C23, branch
`engineering/outcome-confirmation-and-experimental-readiness`); every
change and its reason is listed in section 11.

**Status: declared, not run; implemented and pipeline-checked in 05B, not
approved.** This page fixes how the conventional,
adaptive and memory-aware policies (and a matched fixed-parameter
comparator) are to be compared, **before** any history is collected or
any comparative trial is run. No comparative experiment was run in 05A.
Running one needs the project owner's approval **and** an approved outcome
confirmation source (section 4), which does not exist yet. Until then the
memory-aware policy falls back on every trial, and any comparison would
only measure the frozen adaptive controller twice.

Anything in this protocol that changes before the run is recorded as a new
version of this page with the reason; nothing is changed after a result
has been seen.

## 1. Questions

1. With a fixed, confirmed history from development trials, does the
   memory-aware policy retain objects as well as, better than or worse
   than the frozen adaptive controller and the frozen conventional
   profiles, on paired trials?
2. If memory-aware differs from adaptive, is the difference explained by a
   better **static** initial effort (the matched fixed-parameter
   comparator) or by **context-specific** selection?
3. How often does memory activate, why does it fall back, and what happens
   on the trials where it activates (descriptive only)?

Negative and null results are acceptable answers to all three. A result
from synthetic fixtures, or from trials where memory fell back, is never
reported as a memory benefit.

## 2. Policies

All policies run through the same ROS 2 node, gateway, sensing,
limits, budgets, scenario context and concurrent segmented load as in 04B
(`benchmarks/adaptive_grasping/benchmark.py`). Each runs in its own
launch, one gripper and object per launch, as in 04B.

| Policy | Configuration | Notes |
|---|---|---|
| `conventional` | frozen profiles 0.3.0 | the separately versioned comparator `conventional-concurrent-load-comparator/1` |
| `adaptive` | frozen `adaptive_controllers.yaml` 1.0.0 | unchanged |
| `memory_aware` | adaptive 1.0.0 + memory selection frozen as 1.0.0 (section 6) | falls back to adaptive 1.0.0 itself |
| `adaptive_matched_fixed` | adaptive 1.0.0 with one fixed initial effort per gripper (section 2.1) | a separately versioned comparator, not a profile change |

The frozen conventional and adaptive configurations are **not** changed.
The matched comparator is a per-run configuration passed to the adaptive
controller through `AdaptiveController.with_config`, exactly as a memory
recommendation is, and it is recorded as its own comparator version.

### 2.1 Matched fixed-parameter comparator

The memory-aware policy can change only the initial effort (the one
parameter with an approved bound, ±20 % of the frozen baseline; every
other parameter must equal the baseline, section 6). The matched
comparator answers whether a single better initial effort, chosen from
**the same history and the same confirmations**, would do as well:

- Candidates: the history grid values (section 3.1) for that gripper.
- Rule, declared now: the candidate with the highest confirmed-success
  share over **all** history trials of that gripper (confirmed
  successes / history trials with that value, unknown counted in the
  denominator); ties to the value closest to the frozen baseline, then to
  the lower value.
- It uses no object or environment context: one value per gripper for
  every trial. It is chosen once, after the history and its confirmations
  are frozen and before any evaluation trial.

If memory-aware beats adaptive but not the matched comparator, the result
is reported as static re-tuning, not as experience-specific benefit.

Implemented in 05B C15 as `adaptive-matched-fixed-comparator/1`
(`grasping_control.memory.matched`). The rule is unchanged. Two points the
implementation makes explicit:
- "confirmed success" is the store's resolution of the confirmations to
  `CONFIRMED_SUCCESS`;
- history trials off the grid are counted and reported apart, never as a
  candidate.

Every policy runs through `benchmarks/adaptive_grasping/benchmark.py`
(05B C14):
- the memory-aware and matched policies open only a verified frozen
  history of their own gripper;
- the memory-aware policy's decisions go to `memory_decisions.jsonl` and,
  before use, to the run's evaluation database, where they are linked to
  their executions (05B C21).

## 3. History

### 3.1 Population

The memory-aware controller recommends only tuples some earlier trial
actually ran (similarity-weighted medoid, never an average). A history
made only of frozen adaptive runs contains only the baseline tuple, so
memory could never recommend anything else. The history is therefore a
declared **collection** run:

- Policy: the adaptive controller 1.0.0 with its initial effort replaced
  by a grid value per trial; every other parameter at the frozen
  baseline.
- Grid, per gripper, relative to the frozen baseline initial effort:
  0.8, 0.9, 1.0, 1.1, 1.2 (Franka 16, 18, 20, 22, 24 N; Robotiq 2.0, 2.25,
  2.5, 2.75, 3.0 N*m), all inside the approved band and effort range.
- Scenarios: scenario set v2, **development split, repetition 0** only,
  both grippers (60 scenarios per gripper, 300 collection trials per
  gripper).
- Recorded through the existing experience recorder (application records
  only, `grasp-experience/2`, DB v5), one database per gripper.
  Evaluator records are written to a separate file and never to this
  database (section 8).

Declared in 05B C10 as `config/experience_collection.yaml`
(`experience-collection-config/1` 1.0.0, status `declared`). Run by
`benchmarks/experience_collection/collect.py` (05B C11), which:
- refuses the full collection unless that status is `approved`;
- takes the task context of every trial from the explicit task inputs
  (`task_inputs_v1.yaml`), not from the scenario or the simulator;
- writes bench sensing candidates, when that experimental option is on, to
  a file only.

### 3.2 Ordering

Trials run in scenario-file order; within each scenario, the grid values
in an order shuffled per scenario with seed 2026 (recorded in `run.json`).
Every trial's `finished_at` and every confirmation's arrival time must be
earlier than the first evaluation decision; the as-of rule then makes the
order irrelevant except for the medoid's recency tie-break, which is
recorded with each decision.

### 3.3 Confirmations

Every history trial is offered to the approved confirmation source
(section 4) under the same procedure; the source never sees the
evaluator's classification. Trials it does not confirm stay **unknown**
and never support memory. Synthetic confirmations are refused
(`accept_synthetic` false in the run's confirmation policy). The store's
confirmation policy authorises exactly the approved source and nothing
else.

Implemented in 05B C11 as a step separate from collection:
`collect.py ingest`, using `grasping_control.memory.ingestion`.
- It requires a policy file (`confirmation-policy-file/1`) naming the
  authorised sources. The default names none.
- It refuses `accept_synthetic`, unknown fields and frozen histories.
- It stamps each confirmation's arrival time.
- It records every receipt, accepted or refused, in `ingestion.jsonl`.

### 3.4 Freeze

When collection and confirmation are complete, each database is copied
read-only, and its SHA-256, row counts (experiences, confirmations,
rejections) and confirmed-success / failure / unknown counts per grid
value are recorded. The matched comparator is chosen (section 2.1). Only
then does any evaluation trial run.

Implemented in 05B C12 (`grasping_control.memory.freeze`,
`collect.py freeze`).
- The database is checkpointed and made read-only (mode 0444) in place,
  not copied.
- The manifest (`experience-history-freeze/1`) records the hash, the
  collection configuration, the software revision, the counts per grid
  value, and the confirmation sources and arrivals.
- Readers get a verified, read-only view that refuses writes.
- The matched choice is made once, before the first evaluation trial
  (05B C16).

## 4. Confirmation source (research blocker)

### 4.1 What the contract allows

`outcome-confirmation/1` (C05) accepts two kinds, from a source the
deployment explicitly authorises: `task_level` (a downstream task reports
its own physical criterion) and `operator` (a person reports what they
observed). Only **direct** confirmations of a **retention or placement**
criterion with established grasp causality can support memory. The
evaluator and the simulator are refused as sources. No source is
authorised by default, and none is authorised in this repository.

### 4.2 Approaches investigated

| Approach | Legitimate? | Autonomous? | Notes |
|---|---|---|---|
| Evaluator labels (criterion v2) | **No** | yes | evaluation data; using them would make the experiment measure itself. Refused by the contract and by the research constraints |
| Simulator state (object pose, contacts) read directly | **No** | yes | hidden ground truth; the same objection |
| Controller's own indirect retention evidence (joint positions after the load) | as `indirect` only | yes | already recorded by the adaptive controller; **cannot** support memory (not direct). Could be kept as advisory evidence |
| Operator confirmation | **Yes** | no | supported now. A person watching a simulated trial observes a rendering of the simulator, so it must be labelled `operator`, observed in simulation, and its agreement with criterion v2 reported, not assumed. Slow: about 600 history trials |
| Task-level placement check with a modelled sensor at the place location (e.g. a load cell under a target fixture) | yes, if approved | yes | needs a place phase after the retention test and a **new simulated sensor**, with a declared noise model, its own criterion and code path independent of the evaluator. Not implemented: approval required |
| Wrist external-force estimate during lift (Franka's estimated external wrench from joint torques) | yes, if approved | yes | carried mass is a physical signal available on the real arm. The simulation has no arm model; would need a modelled sensor and approval. Not implemented |
| Downstream task success reported by another application (pick-and-place monitor) | yes | yes | the intended real deployment path; no such task exists in this repository |

### 4.3 Recommendations for 05B

1. Decide whether a **modelled task-level sensor** is acceptable as an
   autonomous source in simulation. The recommended candidate is a
   placement check by a load cell at a target fixture: it measures the
   **task's** criterion (object placed), not the grasp evaluator's, is
   physically plausible on real hardware, and keeps the grasp causality
   explicit (a placement failure after a released grasp is `ambiguous`).
   Requirements before use: its own versioned criterion and noise model,
   no import of or data from the evaluator, its own authentication entry,
   and an offline agreement study against criterion v2 on development
   trials that is reported but never fed back.
2. As a non-autonomous pilot, a small **operator** confirmation set on
   development trials can exercise the full path with real (human)
   evidence; it is labelled as such and is not an autonomous result.
3. Keep the controller's indirect retention evidence advisory; do not
   promote it to direct.
4. Do **not** create confirmations from evaluator labels, simulator
   state or synthetic fixtures for any experiment.

None of these was implemented in 05A.

### 4.4 05B outcome

05B investigated optical and load sensing (outcome-sensing-investigation,
sections 1 to 4). It recommended two bench laser displacement beams and
built them as an experimental, default-off prototype with its own sensor
model and criterion, `bench-laser-retention/1`.

The development-only validation:
- 124 grasp trials;
- no disagreement with a valid criterion v2 label;
- only 9 valid failures.

Corrected in 05C: 124 trials, 120 of them grasp trials and 4 empty
closures; 7 reference-valid failures (`outcome-sensing-investigation.md`,
section 9).

It also prepared an operator pilot, which awaits annotation.

**Neither source is authorised.** The blocker in this section remains: no
history trial can be confirmed until the project owner approves a source
(results document, section 13).

## 5. Evaluation conditions

| Condition | Scenarios | History | Trials per gripper and policy |
|---|---|---|---|
| E1 repeat-object | development, repetitions 1 and 2 | fixed (section 3) | 120 |
| E2 novel-object | validation, once, after E1 | the same fixed history | 96 |

- E1 uses the same objects, placements and loads as the history, at the
  seeded offset placements; it is the favourable, in-distribution case and
  is reported as such.
- E2 uses objects that are not in the history. It runs once, after E1,
  with nothing changed.
- **The reserved evaluation split is not run** and is not part of this
  protocol.
- Pairing: for each gripper, scenario and repetition, all four policies
  run on the same scenario (object, placement, offset seed, load), each in
  its own launch. A trial whose pair is incomplete (relaunch or a release
  problem) stays in the denominator of its own policy and is listed.
- Policy order per launch group: conventional, adaptive,
  adaptive_matched_fixed, memory_aware, as recorded.
- Fixed history: evaluation trials are recorded to a **separate** per-run
  database for audit and are never read by memory during the run. No
  confirmation is accepted into the history database after the freeze.

Implemented in 05B C16 (`benchmarks/memory_aware_experiment/experiment.py`).
The plans are written for both conditions:

| plan | launch groups | pairs | file |
|---|---|---|---|
| E1 | 30 | 240 | `results/memory_aware_experiment/plan/plan_E1.json` |
| E2 | 16 | 192 | `plan_E2.json` |

- Each policy runs in its own launch, in the declared order.
- Evaluation databases are per policy and object.
- The history hash is checked after every group.
- A run is refused without an approval file (`experiment-approval/1`).
  `--pipeline-check` (at most 4 development trials, never analysed as a
  comparison) is the only exception.

An online-learning condition (evaluation trials and their confirmations
becoming history as they arrive) is a different question and is **not**
part of this protocol; it needs its own declaration.

## 6. Frozen configuration

| File | Version | SHA-256 at declaration |
|---|---|---|
| `config/conventional_profiles.yaml` | 0.3.0, frozen | `75ba576bc44ecbea871866dbff607eb32eb46f94dca1983e360f3d773d49680c` |
| `config/adaptive_controllers.yaml` | 1.0.0, frozen | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| `config/memory_selection.yaml` | 1.0.0, provisionally frozen pending final experiment approval (05B C13) | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| `config/memory_selection.yaml` (superseded) | 0.5.0, provisional | `c09cdbe21ab6e980b55c47d0c8c1e46f002f59e30530db839b0a6bd5d8fd3a59` |

Memory selection 1.0.0 (05B C13) changes only the header, the version and
the status (`provisionally_frozen`, a status the loader now accepts) from
0.5.0: every value is identical, as the comparison of the two files'
data shows. It is frozen **without tuning**:
similarity weights and scales as approved and declared, k = 5, similarity
≥ 0.75, coverage ≥ 0.70, at least 3 confirmed successes, initial effort
band ±20 %, medoid distance scales 0.20, conflict radius 0.20, only the
initial effort bounded. Every other parameter of a recommended tuple must
equal the baseline (a tuple differing elsewhere falls back); the
collection grid (section 3.1) varies only the initial effort, so it never
produces such tuples.

Any tuning of these values would need its own predeclared search on
development history only, judged by a criterion declared in advance, and
must finish before the freeze. None is planned. The run records the
SHA-256 of every configuration file, the git commit and the database
snapshots in `run.json`.

## 7. Metrics

Per gripper, condition and policy, always with total denominators:

- retained (criterion v2, evaluator only) and every other classification;
- invalid evaluations and invalid trials;
- execution problems: release problems, relaunches, potential-loss
  terminations, invalid observations, refused commands (interventions);
- duration;
- effort: initial and final effort limit (mean, distribution);
- load displacement (median and mean);
- memory-aware only: activation rate, fallback rate and the fallback
  reasons (no compatible history, insufficient similarity or coverage,
  too few confirmed successes, conflicting negative evidence, constraint
  refusal, memory unavailable), and the recommended initial effort.

Comparisons:

- paired discordant counts (retained by one policy only) for
  memory_aware against each other policy, and adaptive against
  adaptive_matched_fixed;
- results conditional on activation, reported **descriptively** next to
  the all-trial results, never alone;
- no claim of improvement from 120 or 96 trials per gripper beyond the
  descriptive counts; the run is preliminary, not a powered evaluation.

## 8. Leakage rules

- The application database holds only application records and
  confirmations from the approved source. Evaluator classifications,
  simulator state and scenario identifiers never reach it (guard and
  conversion tests: `test_execution_boundary.py`,
  `test_experience_conversion.py`, the memory import guards).
- Every memory decision is made as of its own time: records finished and
  confirmations arriving later are invisible (`as_of` history, C08). The
  decision log records the time.
- History comes from development repetition 0 only; no validation or
  reserved trial ever enters it. The evaluation databases are never read
  by memory.
- No cross-gripper transfer: retrieval rejects experiences from other
  hardware at the compatibility stage (C10); one database per gripper.
- The matched comparator's value and the memory configuration are fixed
  before the first evaluation trial; nothing is chosen after seeing E1 or
  E2 results.
- Synthetic fixtures are refused by the run's confirmation policy.
- Every memory decision is audited (`memory_decisions`, DB v5) before it
  is used and linked to its execution; the run reports any decision
  without an execution, and any execution without a decision.

## 9. What 05B must implement before running

| item | 05B |
|---|---|
| `benchmark.py` support for `memory_aware` and `adaptive_matched_fixed` (05A adds the policy to the node, not to the benchmark) | done (C14, C15) |
| a collection mode with the per-trial initial-effort grid | done (C10, C11, C12) |
| an approved confirmation source and its authorisation entry (section 4) | **not done**: a candidate (bench lasers) is validated on development trials only, and the operator pilot awaits annotation; neither is approved |
| the analysis script for section 7 | done (C17) |

All of it was exercised end to end on two development trials per gripper
(05B C21, `results/memory_aware_experiment/pipeline_check/`). That is a
pipeline check, not evidence.

## 10. Approval

Not approved yet. The following need the project owner's decision:
the confirmation source (section 4.3), the history design and grid
(section 3.1), freezing memory selection 1.0.0 without tuning (section 6),
and permission to run E1 and E2.

## 11. Changes in 05B, and why

Nothing below changes a hypothesis, metric, condition, policy or frozen
value. Each entry implements or records a point the page had declared, or
makes explicit something the implementation had to decide. No result has
been seen: no E1 or E2 trial was run.

| section | change | reason |
|---|---|---|
| header | status: implemented and pipeline-checked, not approved | 05B built and checked the declared design |
| 2 | the benchmark implements all four policies; decisions are also stored in the run's evaluation database | C14; C21 found that the execution link needs the decision in the same database |
| 2.1 | the matched comparator's implementation and its two explicit points (store resolution of confirmations, off-grid trials) | C15: the declared rule had to name how a confirmed success is counted and what happens to off-grid trials |
| 3.1 | the grid is declared as a configuration file (status `declared`); task context comes from explicit task inputs | C10, C11: the collection must not read the scenario or the simulator for context |
| 3.3 | ingestion is a separate step with a policy file that names no source by default | C11: confirmations must arrive independently of collection |
| 3.4 | the freeze makes the database read-only in place, with a manifest, instead of copying it | C12: one file with a recorded hash leaves no second copy that could diverge |
| 4.4 | the 05B sensing outcome; the blocker stands | C01 to C09 |
| 5 | the pairing plans and the approval gate | C16 |
| 6 | memory selection 1.0.0, provisionally frozen, with its hash | C13, already recorded in that commit |
| 9 | status of each item | 05B |


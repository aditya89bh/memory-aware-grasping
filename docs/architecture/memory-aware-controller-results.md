# Memory-aware grasp controller: results

Engineering assignment 05A ("Memory-Aware Grasp Controller"), branch
`engineering/memory-aware-grasp-controller`, specification
[0005](0005-memory-aware-grasp-controller.md).

This page is a results record, **not** a specification. It records what
was built, how it was checked and what is still open.

- The memory-aware controller retrieves the history of the **same
  gripper**, checks its evidence, may recommend one previously run
  initial parameter tuple, and executes through the unchanged frozen
  adaptive controller. With insufficient evidence, or any error, it runs
  the frozen adaptive controller itself.
- **No comparative experiment was run.** There is no approved autonomous
  outcome-confirmation source, so no real history in this repository can
  activate memory. Every activation shown here uses clearly labelled
  SYNTHETIC confirmations and is a functional test, **not evidence** that
  memory improves grasping.
- Nothing reads simulator ground truth or evaluator labels; no
  cross-gripper transfer; no LLMs, embeddings or vector databases; no
  learning; no new sensors; no slip, hold or stop capability claims. The
  frozen conventional profiles (0.3.0) and adaptive configuration (1.0.0)
  are unchanged. The reserved evaluation split was not run.

## Branch

Based on `main` at `8864711`. Nothing was merged into `main`, and the
research branch was not touched.

## Commits

| Task | Commit | |
|---|---|---|
| C01 | `9ac7910` | declared object context in task inputs |
| C02 | `15a966b` | environment and expected-load context |
| C03 | `d979e69` | `grasp-experience/2`, DB schema 3, audited migration |
| C04 | `8312fc9` | context validation tests |
| C05 | `7baa70b` | outcome confirmation contract `outcome-confirmation/1` |
| C06 | `4881103` | DB schema 4: append-only confirmations, audited refusals, amendments |
| C07 | `4c27c54` | outcome evidence classes |
| C08 | `0addcc6` | as-of history |
| C09 | `3ca4b6c` | confirmation tests end to end |
| C10 | `7d1ae03` | hardware compatibility separate from policy identity |
| C11 | `3792ed1` | selection configuration and structured similarity |
| C12 | `8b48f81` | retrieval ranking (top five) |
| C13 | `73a7c0e` | retrieval tests on both grippers |
| C14 | `94ed0af` | eligibility gates |
| additional (C14 fix) | `184b499` | memory package free of controller imports (C14 broke an import guard) |
| C15 | `121e509` | similarity-weighted medoid selection |
| C16 | `f388727` | negative evidence review |
| additional | `e0150dc` | flaky scenario-leak test: digests masked (pre-existing, about 0.17 % of runs) |
| C17 | `89a1637` | parameter constraints, and the recommendation pipeline (`recommendation.py`) |
| C18 | `4e2da31` | recommendation and fallback tests |
| C19 | `c2504fd` | memory-aware controller and the memory advisor (`advisor.py`) |
| C20 | `e63f980` | DB schema 5: decision audit trail and execution links |
| C21 | `3770b25` | ROS 2 node policy selection and launch arguments |
| C22 | `f9410dd` | demo on both grippers |
| C23 | `f9175e1` | [experimental protocol](memory-aware-experimental-protocol.md) (declared, not run) |
| C24 | `d9e5e13`, `01698ce` | fallback regression on both grippers; the ROS 2 memory-aware launch test |
| C25 | this page | results |

Twenty-five tasks in 26 commits (C24 in two: the unit regression, then the
ROS 2 launch test), plus two additional commits. No task was skipped.
C17 includes the recommendation pipeline and C19 the advisor, because
each is the code those tasks' interfaces need; no commit combines two
tasks.

## Architecture

```
task declarations (object, environment)        frozen adaptive configuration 1.0.0
          |                                                  |
          v                                                  v
   MemoryAdvisor.advise  -- as-of history --> SqliteExperienceStore (DB v5)
          |  query -> compatibility -> similarity -> top 5 -> eligibility
          |        -> medoid -> negative evidence -> constraints
          |  decision recorded BEFORE it is returned (mdec-...)
          v
   MemoryAwareController -- advice --> AdaptiveController.with_config(per trial)
          |                   fallback --> AdaptiveController (frozen, unchanged)
          v
   trial record --> ExperienceRecorder --> experience + decision link
```

- `grasping_control/memory/`: the decision (no controller imports; the
  frozen configuration is read through structural protocols, C14 fix).
- `grasping_control/application/memory_aware.py`: the pre-grasp layer.
  It replaces only the five initial parameters (opening aperture,
  approach speed, contact speed, initial effort, hold effort) for one
  trial; limits, budgets, deadlines, recovery, sensing and the hold rule
  are the frozen controller's. A tuple it cannot run (wrong units, outside
  the effort range, missing values) is refused, and the frozen controller
  runs.
- `application/node.py` is the only non-memory module that imports the
  memory package (guard test).

## Schema and storage changes

| Version | Change |
|---|---|
| `grasp-experience/2` (C03) | declared object context (category, shape, grip width, mass, material, friction) and environment context (expected load and direction), each with its source (`declared`, `measured`, `unavailable`) and unit; parameter selection (source, decision reference); version 1 migrates with unavailable context |
| DB 3 (C03) | `experience_migrations`: every migrated record with its original payload and both digests |
| DB 4 (C06) | `confirmations` (append-only, hashed, `stored_at`, policy version; amendments are new rows) and `confirmation_rejections` (malformed, unauthorised, unknown trial, observed before the trial, duplicates...) |
| DB 5 (C20) | `memory_decisions` (every decision, fallbacks included, hashed canonical record) and `decision_executions` (the trial that executed it); both append-only by trigger |

Migrations run on opening, in one transaction each; a newer database is
refused. Record, trial and confirmation times are distinct. Nothing is
deleted automatically.

## Confirmation mechanism

`outcome-confirmation/1` (C05): a statement after the trial, by someone
other than the policy, about the **physical** outcome (`object_retention`
or `object_placement`), from a `task_level` source or an `operator`, with
reliability (`direct`/`indirect`), grasp causality, observation and
arrival time, and a synthetic flag. Evaluator and simulator sources are
refused, and so are criteria that only acknowledge command execution.
The store's confirmation policy authorises sources explicitly; by default
it authorises **none**, and synthetic confirmations are accepted only by
a test policy.

Evidence classes (C07): `confirmed_success` and `confirmed_failure` (direct
only) are admissible; `indirect_*` are advisory; disagreeing sources give
`unresolved_conflict` (UNKNOWN); ambiguous causality is UNKNOWN. History is
read **as of the decision time** (C08): later records, later confirmations
and the current trial are invisible.

## Similarity and compatibility

- Compatibility (C10): same gripper, backend, native effort and speed
  quantities and units, and a compatible sensing calibration. Other
  grippers are always rejected (no conversion of native values). Policy
  identity is reported separately and does not affect compatibility.
- Similarity (C11, `memory_selection.yaml` 0.5.0): weighted over declared
  pre-grasp attributes: grip width 25 %, mass 20 %, friction 20 %, shape
  15 %, expected load 10 %, material 5 %, category 5 %. Numeric:
  `max(0, 1 - |q - p| / scale)` in the same unit (scales 0.04 m, 0.2 kg,
  0.6, 10 N, provisional); categorical: equal or not; load compared only
  in the same direction. Missing attributes score 0 and keep their weight;
  coverage is the compared share. Measured attributes (contact aperture,
  measured load) are never used.
- Ranking (C12): score, coverage, recency, id; top five.

## Selection and fallback

1. Eligibility (C14): similarity ≥ 0.75, coverage ≥ 0.70, confirmed
   success, valid observations, compatible, initial effort within ±20 %
   of the frozen baseline and its effort range; at least three
   independent supporting trials among the top five.
2. Medoid (C15): among supporting complete tuples, the one minimising
   Σ s_j·d(c, j); d is the mean normalised difference over the five
   parameters (scale 0.20 × |baseline|). Ties: similarity, recency, id.
   Always a tuple that was run; never an average.
3. Negative evidence (C16): a comparable confirmed failure or unresolved
   conflict within 0.20 of the chosen tuple, or a comparable failure that
   cannot be compared, puts the evidence in conflict → fallback (never a
   second choice). Farther failures are cautionary, indirect ones
   advisory; both are recorded.
4. Constraints (C17): only the initial effort has an approved bound
   (±20 % ∩ effort range). Every other parameter must equal the baseline;
   otherwise the tuple is rejected whole (never clipped) → fallback.

Fallback reasons: insufficient evidence (empty, unknown-only, too few
successes, low similarity or coverage, invalid observations, other
gripper, unauthorised or synthetic confirmations under a real policy),
conflicting negative evidence, constraint refusal, memory unavailable
(any store or read error), a decision that cannot be audited, or a tuple
the controller cannot run. Every fallback runs the frozen adaptive
controller with its own configuration.

## ROS 2 interfaces

The application node (`application/node.py`, launch
`conventional_grasp.launch.py`) gains parameters and launch arguments:
`policy` (`conventional` default, `adaptive`, `memory_aware`),
`adaptive_config_file`, `memory_db` (empty: memory disabled, the
memory-aware policy runs the frozen adaptive controller),
`memory_config_file` and `task_file` (declared object and environment).
Memory files are refused for the other policies. When `experience_db`
names the same file, one store records experiences and links decisions.
No new messages or services; the gateway is unchanged.

## Demo results (C22)

`scripts/demo_memory_aware_grasping.py`,
[`results/memory_aware_demo/`](../../results/memory_aware_demo/README.md):

| Gripper | History | Source | Initial effort (baseline) |
|---|---|---|---|
| Franka hand | recorded 04C store (8 trials, all UNKNOWN) | adaptive_frozen | 20 N (20 N) |
| Franka hand | SYNTHETIC confirmed (3) | memory | 22 N (20 N) |
| Robotiq 2F-85 | recorded 04C store | adaptive_frozen | 2.5 N·m (2.5 N·m) |
| Robotiq 2F-85 | SYNTHETIC confirmed (3) | memory | 2.75 N·m (2.5 N·m) |

With the real recorded history, every retrieved trial has coverage 0.05
and no outcome evidence, and the other gripper's trials are rejected at
the compatibility stage: memory falls back. That is the realistic result
today. The synthetic rows only show the decision logic activating.

## Experimental protocol (C23)

[memory-aware-experimental-protocol.md](memory-aware-experimental-protocol.md),
declared and **not run**: conventional, adaptive, memory-aware and a
matched fixed-parameter comparator; history from an initial-effort grid on
development repetition 0; evaluation on development repetitions 1-2 and
then validation; reserved split untouched; frozen configuration hashes,
metrics and leakage rules; and the investigation of confirmation sources
(recommended: a modelled task-level placement sensor, subject to
approval; operator confirmations as a non-autonomous pilot).

## Tests and CI (C24)

Local runs on the final branch (simulation, ROS 2 Jazzy):

| Check | Result |
|---|---|
| repository checks (format, lint, docstrings, mypy strict) | pass |
| repository tests (`tests/`) | 72 passed |
| `grasping_control` unit tests (all `test_*.py` except launch tests) | 1585 passed (1421 before C15) |
| full `colcon test`, all three packages, launch tests included | 2992 tests, 0 failures, 7 skipped; 112/112 CTest targets (before the two C24 additions) |
| `grasping_control` launch tests, three repetitions (as the CI repeat job) | 24/24 targets passed every repetition; 2121 tests, 0 failures, 7 skipped |

What the regression covers:

- **Insufficient evidence is the frozen adaptive controller**
  (`test_memory_fallback_regression.py`, 26 tests): for both grippers, the
  real advisor over a real store with empty, unknown-only, two-success,
  conflicting, nearby-failure, invalid-observation, other-gripper,
  out-of-band, unbounded-change, missing-declaration, unauthorised and
  broken-database histories gives exactly the frozen adaptive controller's
  commands, states, decisions and parameters; a guard case shows the same
  store with enough evidence does change the initial effort.
- **Both grippers through ROS 2** (`test_memory_aware_grasping_ros.py`): a
  fallback trial and a SYNTHETIC-history memory trial over the real
  gateway; the recommended effort reaches the gripper (Franka 22 N, then
  the frozen hold rule's 30 N), decisions are audited and linked, and no
  evaluator data is recorded.
- SQLite migration and persistence (DB 1-5, refused future version),
  confirmations, as-of retrieval, the decision audit trail, gateway
  arbitration and the evaluator separation and observation boundary
  launch tests, the frozen baseline tests and the import guards all pass
  unchanged. No test was weakened; four expectations changed with the
  database version (5, with 6 as the refused future version) and one
  policy test was renamed when the memory-aware policy started using
  memory (C19).

CI: the new tests are registered in `CMakeLists.txt`, so the existing
workflow (`.github/workflows/ci.yml`) runs them, and its repeat job
(`-R '_ros$'`, three repetitions) includes the new launch test. CI itself
on the pushed branch: `cc4061d` (C25) passed both jobs. Of the earlier
05A pushes, 11 of 27 runs failed. One was C14's import-guard violation
(fixed in `184b499`); in the failed runs inspected, the others were
intermittent failures of timing-sensitive gateway launch tests
(cancellation recovery, deadlines, controller deactivation, session
lifecycle, grasp cycle, adjustment under load, adaptive grasping) that
05A did not change, and that passed on later pushes and in the local
three-repetition run. They cluster when several pushes ran CI at once.
Their root cause is **not** established; see Known limitations.

## Known limitations

- **Research blocker:** no approved autonomous confirmation source; the
  memory-aware policy cannot activate on real history and no benefit is
  claimed.
- Only the initial effort can change. A history whose trials vary other
  parameters always falls back (no approved bounds for them).
- The 04C recorded history declares only the category (coverage 0.05);
  new recordings carry declared context only if the task declares it.
- Numerical scales, the conflict radius and the medoid distance scales are
  provisional (`memory_selection.yaml` 0.5.0), not tuned.
- `benchmarks/adaptive_grasping/benchmark.py` does not run the
  memory-aware policy yet.
- No staleness or expiry policy; no confirmation transport or
  authentication beyond configured source identifiers.
- Intermittent CI failures of timing-sensitive gateway launch tests
  (Tests and CI), not caused by and not investigated in 05A; they need
  their own root-cause task before integration.
- All results are simulation (MuJoCo through ROS 2); the known Franka
  joint-limit and timing limitations remain.

## Outstanding decisions for 05B

1. The autonomous confirmation source (protocol section 4.3): a modelled
   task-level placement sensor, a wrist-wrench estimate, or operator
   confirmations only.
2. The history design and initial-effort grid (protocol section 3.1).
3. Freezing memory selection as 1.0.0 without tuning, or a declared tuning
   step on development history.
4. Bounds for the other initial parameters, or keeping them at the
   baseline.
5. Confirmation transport, authentication and staleness policy.
6. Benchmark support for the memory-aware policy and the matched
   comparator, and approval to run E1 and E2.

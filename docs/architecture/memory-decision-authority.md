# Memory decision authority and historical evidence quality (06B)

Assignment 06B addresses the two weaknesses found by the 06A comparative
evaluation ([comparative-evaluation-06A.md](comparative-evaluation-06A.md)):

1. invalid and missing historical trials biased memory recommendations;
2. memory changed only the initial effort, which the adaptive controller
   then escalated to the frozen holding effort in nearly every trial, so
   the final grip was the same with and without memory.

This document is the design record: the audit (C01), the evidence-quality
rule (C02), the holding-effort evidence audit (C03), the selection policy
(C04) and the controller integration (C05). The tests, the development
experiment and the decision analysis are reported in
[memory-decision-authority-results.md](memory-decision-authority-results.md).

ADRs [0005](0005-memory-aware-grasp-controller.md) and
[0006](0006-software-only-simulation-supervised-memory.md) are unchanged.

## 1. Repository audit (C01)

### 1.1 The decision path

`memory.recommendation.recommend` runs, before the grasp:

1. as-of history (`memory.history`);
2. compatibility, similarity, top k = 5 (`memory.retrieval`);
3. eligibility gates (`memory.eligibility.assess_eligibility`);
4. similarity-weighted medoid of the supporting tuples (`memory.medoid`);
5. negative-evidence review (`memory.negative`);
6. parameter constraints (`memory.constraints`).

Any stage that does not pass makes the decision fall back to the frozen
adaptive baseline (`adaptive_controllers.yaml` 1.0.0, SHA-256
`fb8678f0…`).

### 1.2 Where historical evidence quality enters

| Place | Effect of evidence quality |
|---|---|
| `eligibility.assess_eligibility` | Assigns each retrieved experience one role: supporting, negative or rejected. A supervisory label stands for the outcome only when the experience has no confirmed evidence. A label with an invalid evaluation is rejected: "invalid evaluation … never eligible". In the frozen histories the invalid evaluations also carry the application's `indirect_negative` class, so they are rejected as "indirect evidence only (advisory)". **Invalid evaluations therefore already count neither as success nor as failure.** |
| Top k = 5 (`retrieval`) | Rejected experiences still occupy retrieval slots. |
| `medoid.select_medoid` | The medoid is taken over the supporting successes only. **This is the bias mechanism.** When a five-effort sweep (16/18/20/22/24 N; 2.0/2.25/2.5/2.75/3.0 N·m) loses an effort to an invalid evaluation or to a trial that was never stored, the remaining successes are no longer symmetric about the baseline. Their similarity-weighted medoid then moves off the baseline. |
| `negative.review_negative_evidence` | Indirect negative evidence is advisory and never blocks. Valid failures within the conflict radius block. |

Missing trials are never represented in a history: no experience exists
for them. Nothing upstream counts them as success or failure. Their
effect is indirect: through the shape of the remaining sweep (above).

### 1.3 Where holding-effort changes are blocked

| Place | What it does with `hold_effort` |
|---|---|
| `config/memory_selection.yaml` 1.0.0, `constraints.bounded: [initial_effort]` | Only the initial effort has an approved bound. |
| `selection_config.APPROVED_BOUNDED = ('initial_effort',)` | A file naming any other bounded parameter is refused. |
| `constraints.constrain` | Every recommendable parameter without a bound must equal the baseline. A tuple with a different hold effort is rejected whole ("outside the validated limits"). |
| `medoid` and `negative` | Already include `hold_effort` in the tuple distance (scale 0.20). |
| `application.memory_aware.MemoryAwareController._override` | **Already applies** a recommended `hold_effort`: `_with_initial` replaces `contact_effort` and `hold_effort` in the adaptive configuration. It checks units and the frozen effort range [`effort_min`, `effort_max`], and otherwise falls back ("recommended tuple refused"). |
| `application.adaptive` `_effort_rule` | Moves the effort limit toward `hold_effort` through the gateway's adjustment service. Each step is at most `max_step` and stays within the effort range. Steps are at least `min_interval_s` apart, there are at most `max_adjustments` of them, and each has `adjustment_deadline_s`. A refusal, or an adjustment that was not sent, stops further adjustment. An expired deadline ends the trial (communication failure). If hold equals initial, no rule applies. |

So the block is in the selection configuration and the constraints, not
in the controller.

The data block is independent of the configuration. In all 600 frozen
experiences, `hold_effort` equals the baseline: 30 N for Franka and
3.5 N·m for Robotiq. The collection varied only the initial effort. The
history therefore holds no evidence for choosing a different holding
effort, whatever the constraints allow.

### 1.4 Configuration identities at the start of 06B

| File | Version | SHA-256 |
|---|---|---|
| `memory_selection.yaml` | 1.0.0 (`provisionally_frozen`) | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| `memory_eligibility_sim_supervised.yaml` | `memory-eligibility/2+sim-supervised` (frozen) | `923bc4aecbb18eacdea511887d6cdbf88ca5c062ccb136c0b710bca9330d0d70` |
| `adaptive_controllers.yaml` | 1.0.0 (frozen) | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| Franka history | frozen | `bd0bae439196ff0b850ea936563746dd7019dc3a28eb5a40b8aef22b132abcf5` |
| Robotiq history | frozen | `96e0fff4f5f4439d098fcdbfa667109d58fc22d021d76fa00e382acf7cdd5b30` |

None of these files is modified by 06B.

## 2. Historical evidence quality (C02)

### 2.1 The 17 Franka recommendations of 06A

Every one of the 17 Franka effort changes in 06A came from one of two
cases. In E1 (8 changes) the query was a `cyl_s040_h060_m0050_f050` task.
In E2 (9 changes) it was a `cyl_s025_h060_m0050_f050` task that retrieved
the same `cyl_s040_h060_m0050_f050` sweeps. In each case the supporting
experiences were the successes of a sweep that had lost efforts:

| Sweep (Franka, repetition 0) | 16 N | 18 N | 20 N | 22 N | 24 N |
|---|---|---|---|---|---|
| cyl_s040_h060_m0050_f050 down_10n | success | not stored | invalid evaluation | success | success |
| cyl_s040_h060_m0050_f050 down_2n5 | success | success | success | success | not stored |
| cyl_s040_h060_m0050_f050 down_5n | success | success | invalid evaluation | success | success |
| cyl_s040_h060_m0050_f050 lateral_2n5 | success | success | not stored | success | not stored |
| cyl_s040_h060_m0250_f050 down_2n5 | success | invalid evaluation | success | not stored | success |

The cases differ by sweep:

- **down_5n.** Without the 20 N trial, four successes are symmetric about
  the missing baseline, and the tie-breaking picks 18 N.
- **down_10n and lateral_2n5.** The lost efforts leave the medoid at 22 N.

A "not stored" trial was attempted: its execution record exists, but
the application stored no experience for it (`labelling.jsonl`: "no
stored experience for the trial").

The Robotiq history has four incomplete sweeps. All four are
`cyl_s025_h060_m0050_f100` tasks whose efforts are failures or invalid
evaluations. They contain no success, so they never supported a
recommendation. The two Robotiq changes of 06A (`tall_s035…` down_5n,
2.25 N·m) come from a complete sweep with a genuine failure at 3.0 N·m.
They are not affected by the rule.

### 2.2 The rule: `evidence-quality/1`

`grasping_control.memory.evidence_quality`, index schema
`memory-evidence-quality/1`:

- Each planned trial of a sweep has exactly one status:
  - `success` or `failure`: a valid criterion v2 supervisory label of a
    stored experience;
  - `invalid_evaluation`: stored, but its evaluation is invalid;
  - `not_stored`: attempted, but there is no experience;
  - `not_attempted`.
- A sweep is **complete** when every planned effort is `success` or
  `failure`.
- An experience may **support** a recommendation only if its own status
  is valid **and** its sweep is complete.
- Invalid evaluations never count as success or failure. This was
  already true; the index now states it explicitly as well.
- Missing trials are not represented. Nothing is fabricated for them.
- A valid **failure** stays comparable negative evidence whatever its
  sweep. It can only make a decision fall back; it never moves the
  medoid.
- An experience absent from the index never supports.
- Unqualified experiences stay in the history and appear in every
  decision record with their reason, for audit.

**The index.** `benchmarks/experience_collection/evidence_quality.py`
generates it offline. Its inputs are:

- the collection plan: `experience_collection_sim_supervised.yaml` 1.0.0
  and the development scenarios;
- `attempts.jsonl`;
- `labelling.jsonl`;
- the frozen history, opened read-only to check that every stored
  experience is planned and accounted for.

The index names no scenario: sweeps are opaque digests (a test checks
this). The audit report, which names scenarios for people, is a separate
file that no decision reads.

### 2.3 The policy: `memory-eligibility/3+evidence-quality`

`config/memory_eligibility_evidence_quality.yaml` uses schema
`memory-eligibility-policy/2` and has status `development`. It is policy
2 (simulation-supervised labels) plus the rule above, and pins the index
by SHA-256. Schema 2 differs from schema 1 in two ways:

- it may pin several selection configurations, each by version and
  SHA-256;
- it may have the status `development`, which means it is used in
  development experiments only.

`memory_selection.yaml` 1.0.0, `memory-eligibility/1` and
`memory-eligibility/2+sim-supervised` are unchanged.

| File | Identity |
|---|---|
| `memory_evidence_quality_sim_supervised_v1.json` | `9ba4ec8a85d36e6308f5f75b59d298a6da2eac0e45c9f32658c1a67384b570d6` |
| `memory_eligibility_evidence_quality.yaml` | see section 4.4 (pins 1.0.0 from C02; 2.0.0 added in C04) |

### 2.4 Index contents

| | Franka | Robotiq |
|---|---|---|
| Planned trials | 300 | 300 |
| Planned sweeps | 60 | 60 |
| Complete sweeps | 55 | 56 |
| Trial statuses | 290 success, 2 failure, 3 invalid, 5 not stored | 259 success, 35 failure, 6 invalid |
| Stored experiences indexed | 295 | 300 |
| Successes excluded (incomplete sweep) | **17** | 0 |
| Failures kept as negative evidence | 2 | 35 |

### 2.5 Effect on activation and fallback

These figures are readiness statistics: no trial is run. Each gripper
has 60 distinct development (object, load) queries, as in 05F C13. The
queries use `benchmarks/experience_collection/readiness.py` and
selection 1.0.0. Results are in `results/memory_decision_authority/c02/`.

| Gripper | Policy | Memory | Fallback | Effort ≠ baseline | Fallback reasons |
|---|---|---|---|---|---|
| Franka | 2 (06A) | 59 | 1 | 4 (18 N ×2, 22 N ×2) | conflicting negative evidence 1 |
| Franka | 3 | 54 | 6 | 0 | conflicting negative evidence 1, insufficient evidence 5 |
| Robotiq | 2 (06A) | 52 | 8 | 1 (2.25 N·m) | insufficient evidence 8 |
| Robotiq | 3 | 52 | 8 | 1 (2.25 N·m) | insufficient evidence 8 |

**Franka activation.** Activation falls from 59/60 to 54/60. The five
new fallbacks are the five incomplete-sweep tasks. With the rule, memory
recommends the baseline effort for every Franka task it is active on.

**Trace of the recorded 06A decisions.** The trace reads only the
supporting experiences recorded in `comparative.json`. It reads no
outcome and re-runs nothing. Under the rule:

- **Franka:** all 17 recorded effort changes (E1 8, E2 9) would fall
  back. Each had 0 qualified supporting experiences, and 3 are needed.
- **Robotiq:** the 2 changes stay, with 4 of 4 qualified.

The E2 records were used for this attribution only. The rule was
defined from the collection plan and the labelling records, and nothing
was tuned against E2.

The rule removes the evidence artefact. It does not create a
recommendation: with the 600-trial history, memory now only confirms
the baseline initial effort on Franka.

Reproduce:

```bash
python benchmarks/experience_collection/evidence_quality.py \
  results/experience_collection/sim_supervised_v1 \
  --index ros2_ws/src/grasping_control/config/memory_evidence_quality_sim_supervised_v1.json \
  --audit results/experience_collection/sim_supervised_v1/evidence_quality_v1_audit.json \
  --trace results/memory_aware_experiment/E1/comparative.json \
  --trace results/memory_aware_experiment/E2/comparative.json
```

```bash
python benchmarks/experience_collection/readiness.py \
  --history results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite \
  --history results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite \
  --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_evidence_quality.yaml \
  --json results/memory_decision_authority/c02/readiness_policy3.json
```

The histories are the gunzipped frozen `experience.sqlite.gz`; their
SHA-256 values must match `experience.sqlite.frozen.json`.

## 3. Holding-effort evidence audit (C03)

### 3.1 What exists

`results/adaptive_grasping/tuning/` holds the 04B C20 predeclared
tuning. It has 12 conditions, each a 60-trial run on the development
split (repetition 0, scenario set v2, anchored support, criterion
`evaluator-retention/2`). Each condition is one hold effort combined
with one of two contact-speed families:

| Gripper | Hold levels | Family identical to frozen adaptive 1.0.0 except the hold effort | Initial effort | Retained of 60 at each hold level (in that family) |
|---|---|---|---|---|
| Franka | 20 / 30 / 40 N | `slow` (approach 0.1 m/s until 0.01 m, contact 0.05 m/s) | 20 N in every trial | 55 / 59 / 57 |
| Robotiq | 2.5 / 3.5 / 4.5 N·m | `frozen` (1.5 rad/s, no margin) | 2.5 N·m in every trial | 51 / 52 / 52 |

The 600-trial memory history is the reverse design: it varies the
initial effort with the hold effort fixed at 30 N or 3.5 N·m. It
provides **no** evidence for selecting a different holding effort, and
nothing here treats it as if it did.

### 3.2 Audit

`benchmarks/memory_decision_authority/hold_evidence_audit.py` writes
`results/memory_decision_authority/c03/hold_evidence_audit.json`. It runs
nothing and changes nothing.

| Check | Finding | Verdict |
|---|---|---|
| Gripper compatibility | `franka_hand`/`trajectory` and `robotiq_2f85`/`trajectory`, the frozen configuration's hardware | pass |
| Object and task-context availability | The records declare only `object_category` and `release_after`. None of the seven weighted similarity attributes is recorded: width, mass, friction, shape, material and expected load (two fields). The trials were run before declared task inputs existed (05A C01). The attributes could be reconstructed from the task-input files by object name, but that is a reconstruction, not recorded provenance. | **fail** |
| Criterion v2 validity | Every evaluation is `evaluator-retention/2`. There are 1–4 invalid evaluations per condition. | pass |
| Initial effort consistency | Every commanded grasp is at the baseline initial effort (20 N; 2.5 N·m). | pass |
| Holding-effort variation | Three levels per gripper, at the baseline initial effort only. There is no joint variation of initial and holding effort. | partial: hold-only |
| Execution record completeness | 60 application records, 60 evaluations and 60 load records in every condition, with matching trial ids | pass |
| Trial provenance | Configuration digest per condition, status `seed`, version `0.1.0+tuning.*`. Every condition ran at software revision `f6bf785`. The records are `diagnostic_only` application records. They were never converted to experiences, labelled by the offline supervision pipeline or frozen. | **fail** as memory evidence |
| Comparability of conditions | The selected family matches frozen adaptive 1.0.0 except in hold effort. The other family differs in approach margin and contact speed. **All 12 conditions predate three controller fixes** that the 600-trial history and the current controller include: `b81415e` (closing starts from fingers at rest), `d17010f` (stall detection armed only after closing-direction motion) and `6532af6` (missing joint states). These fixes change contact detection and the trial endings observed in tuning. | **fail** |
| Replication | One trial per (context, hold level); 57 Franka and 56 Robotiq contexts have a valid outcome at all three levels | weak |

### 3.3 Conclusion

The tuning runs establish one thing: holding efforts of 20–40 N
(Franka) and 2.5–4.5 N·m (Robotiq) were executed on every development
context by an earlier controller revision. They ran through the
gateway's bounded adjustment, with the retention shown above. They
**cannot** support per-context memory recommendations of the holding
effort, for four reasons:

- they are not experiences of the current controller;
- they carry no similarity attributes;
- each (context, hold level) has one trial;
- they vary hold only at the baseline initial effort, so a recommendation
  that changes both efforts would be an untested combination.

Selection 2.0.0 (section 4) therefore leaves the holding-effort
recommendation **disabled**.

### 3.4 Proposal: a small development-only factorial experiment

This is a proposal only. It has not been run, it needs approval, and it
is not the final comparative evaluation.

- **Controller.** The current controller (`adaptive_controllers.yaml`
  1.0.0) with only the efforts overridden.
- **Recording and freezing.** Trials are recorded through the existing
  collection runner, experience recorder and offline supervision
  pipeline, then frozen as a separate history
  (`sim_supervised_hold_v1`). The 600-trial histories are not touched.
- **Scope.** Development split, repetition 0, the 60 contexts per
  gripper of the 600-trial collection. No validation or reserved
  scenario.
- **Stage A, hold only (240 trials).** Baseline initial effort × hold
  {20, 40} N or {2.5, 4.5} N·m: 60 contexts × 2 levels × 2 grippers. The
  existing history already has the baseline hold (30 N; 3.5 N·m) at the
  baseline initial effort. With Stage A, every context then has a
  complete three-level hold sweep, which the evidence-quality rule can
  qualify by sweep completeness.
- **Stage B, both efforts (120 trials).** Initial {16, 24} N or {2.0,
  3.0} N·m × hold {20, 40} N or {2.5, 4.5} N·m, on 15 contexts per
  gripper, chosen before the run: each of the 15 development objects at
  its heaviest load (down_10n). This gives joint evidence for "change both" at
  the corners.
- **Total.** 360 trials, fewer than the 600-trial collection.
- **Bounds.** The tuned ranges above, inside the frozen effort ranges
  [10, 40] N and [1, 5] N·m. Hold 20 N equals the Franka initial effort,
  so no adjustment is made.
- **Decision rule.** Declared before the run. Holding-effort
  recommendation is enabled only if every hold sweep a decision relies
  on is complete under `evidence-quality/1`.

Reproduce the audit:

```bash
python benchmarks/memory_decision_authority/hold_evidence_audit.py \
  --json results/memory_decision_authority/c03/hold_evidence_audit.json
```

## 4. Selection policy 2.0.0 (C04)

### 4.1 The configuration

`config/memory_selection_v2.yaml` uses schema `memory-selection-config/2`,
version **2.0.0** and status `development`. It is a separate file:
`memory_selection.yaml` 1.0.0 is unchanged (SHA-256 `cd1e70bd…`,
checked by a test), and schema 1 files load and behave as before.

| | 1.0.0 | 2.0.0 |
|---|---|---|
| Similarity weights, attributes, k = 5 | approved values | unchanged |
| Gates: similarity 0.75, coverage 0.70, ≥ 3 supporting | yes | unchanged |
| Initial-effort bound | ±20 % of the baseline (`initial_effort_band`) | explicit range per gripper, native units: Franka [16, 24] N, Robotiq [2.0, 3.0] N·m |
| Holding-effort bound | none: baseline retained | separate entry, **disabled**: baseline retained; the missing evidence is stated |
| Opening aperture, approach and closing speed | baseline retained | unchanged |
| Medoid of observed tuples; distance scales 0.20 | yes | unchanged |
| Negative evidence, conflict radius 0.20 | yes | unchanged |
| Fallback to the frozen adaptive baseline | yes | unchanged |

### 4.2 Where the bounds come from

**Initial effort.** In the frozen 600-trial collection, every development
context was executed and labelled at these efforts. This is the
validated development evidence. The range is numerically the same as
the 1.0.0 band, now stated in native units. It is not the gateway's
effort range: the gateway's [10, 40] N and [1, 5] N·m are safety limits,
not validated recommendation ranges. The explicit ranges are intersected
with them at run time.

**Holding effort.** No validated evidence exists (section 3). The entry
is disabled, and its `evidence` field states why. While disabled, the
bound keeps the baseline holding effort, and a past trial with another
holding effort is rejected at eligibility. It cannot support, so it
cannot become the medoid. The schema already accepts an enabled
holding-effort range per gripper. Enabling it needs a new configuration
version backed by the evidence proposed in section 3.4.

### 4.3 Rules (`memory-parameter-constraints/2`)

- Each effort is checked against its own range for the baseline's
  gripper, in the baseline's unit. The range is intersected with the
  frozen effort range. A range in another unit, or a gripper without a
  range, is a violation.
- A disabled bound and every other parameter must equal the baseline.
- A tuple that fails any check is rejected whole and never clipped. The
  decision then falls back.
- Eligibility applies the same bounds to past trials. Only experiences
  inside every bound can support, so the medoid only selects tuples
  that pass the constraints. The medoid only selects observed tuples,
  so an untested combination of initial and holding effort cannot be
  produced.

### 4.4 Effect and identities

On the development queries with policy 3, selection 2.0.0 makes the
same decision as 1.0.0 for every query
(`results/memory_decision_authority/c04/`):

- Franka: memory 54, fallback 6, all at 20 N;
- Robotiq: memory 52, fallback 8, one at 2.25 N·m.

This is expected. The initial ranges equal the old band, and the
holding effort stays disabled.

| File | Version | SHA-256 |
|---|---|---|
| `memory_selection_v2.yaml` | 2.0.0 (development) | `9ad325d734e6eebf2cedc5aeb8e00e65fc34904c966b982547c3a631fc4e5dab` |
| `memory_eligibility_evidence_quality.yaml` | `memory-eligibility/3+evidence-quality` (development; pins 1.0.0 and 2.0.0) | `b57bb80aa2c73b399cc96f4bed4fe15f7d5f89c7c76159f5e14e8778ea5d27a2` |
| `memory_evidence_quality_sim_supervised_v1.json` | `evidence-quality/1` | `9ba4ec8a85d36e6308f5f75b59d298a6da2eac0e45c9f32658c1a67384b570d6` |
| `memory_selection.yaml` | 1.0.0 (unchanged) | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |

## 5. Controller integration (C05)

The C01 audit found that the controller already applies a recommended
holding effort. So the integration changes only what is required:

| Change | Where |
|---|---|
| Memory may recommend a holding effort when the selection configuration enables its bound. 1.0.0 never does; 2.0.0 does not while the bound is disabled. | `memory.constraints`, `memory.eligibility` (C04) |
| The execution record states the authority over each effort. `effort_authority` gives, for the initial and the holding effort, the frozen baseline value, the value the trial ran, the native unit and the source (`memory` or `baseline`). The record schema is now `memory-aware-execution-record/2`; the change is additive and nothing else in the record changes. | `application.memory_aware` |

**How a recommended tuple runs.** It replaces the closing command's
effort limit (the initial effort). Its holding effort becomes the target
of the adaptive controller's existing contact-confirmed hold rule
(`_effort_rule`). The holding effort is reached only through that rule:

- after contact is confirmed and the fingers have settled;
- through the gateway's effort-adjustment service, bound to the owning
  grasp goal;
- at most `max_step` per adjustment (10 N; 1 N·m);
- at least `min_interval_s` apart (0.1 s);
- at most `max_adjustments` times (4);
- each adjustment within `adjustment_deadline_s` (0.5 s);
- inside the frozen effort range.

**Unchanged.** Everything else comes from the frozen adaptive
configuration (`with_config`; tested field by field):

- gateway command authority and validation;
- sensing, contact detection and the state machine;
- the execution deadlines;
- recovery (`report_unresolved`).

A refused adjustment stops the rule, and the trial continues at the
current limit. An unanswered adjustment ends the trial as a
communication failure that needs recovery. Nothing is retried, released
or re-grasped automatically.

**When the holding effort equals the initial effort.** No adjustment is
made: the rule does not apply.

**Defence in depth.** The controller still refuses a tuple outside the
frozen effort range or in another unit, and falls back to the frozen
adaptive controller.

The ROS 2 node and its parameters are unchanged. Development
experiments select the configuration and policy through the benchmark
harness (section 7 of the results document).

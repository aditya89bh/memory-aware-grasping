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

# 0005: Memory-aware grasp controller

Status: approved design scope, provisional numerical configuration; implementation pending.
Decision date: 2026-12-14.
Base: main at 66114ba73101a727757bbc052a853c44384759a9.
Scope: simulation, ROS 2 and MuJoCo, Franka Hand and Robotiq 2F-85, same-gripper retrieval only.

## 1. Research objective and baseline

Test whether persistent experience improves grasp execution relative to the frozen conventional and reactive adaptive controllers, without giving the memory-aware policy privileged observations, different operating limits or a larger per-trial execution budget. A null or negative result is acceptable.

The existing memory schema is grasp-experience/1; SQLite database schema is 2. See [experience memory results](experience-memory-foundation-results.md), [adaptive controller results](adaptive-controller-results.md), [sensing results](adaptive-sensing-foundation-results.md) and [stabilisation results](integration-branch-stabilisation-results.md). Existing recording is optional and does not influence execution. In the documented 16-trial recording run all outcomes were unknown; the tested pre-grasp query had 0.18 information coverage and tied within category. This is a data and evidence problem, not a reason to replace SQLite.

## 2. Approved experience scope (Action 2)

One experience per completed trial, with stable experience and trial identifiers, timestamp, software/configuration provenance and source record traceability. Preserve existing fields and extend versioned contracts only where necessary.

- Object category and shape; declared dimensions including intended gripping width, mass, material and friction when available.
- Gripper configuration, backend, native effort/speed semantics and sensing calibration.
- Initial and final gripping parameters, sensor observations, adaptive actions, outcome evidence and execution duration.
- Retain existing task/environment context (support, orientation or expected load if legitimately provided); distinguish expected from observed load.
- Record the provenance and validity of every attribute: declared, measured, estimated or unavailable. Unknown values remain missing. Units and meanings must be explicit. Friction is a declared estimate for a specified surface pair, not an intrinsic material constant.
- Only information available through a legitimate task input, upstream system or application observation may enter memory. Do not populate fields by reading hidden simulator truth or evaluator records.
- Defer hardware wear estimation, automatic material identification, automatic friction estimation and deformability estimation.

Maintain old records and migration compatibility; do not fabricate missing historical fields. Task context must be captured before initial selection; contact aperture measured during a trial cannot be used as a pre-grasp feature for that same trial.

## 3. Outcome evidence (Action 3)

Maintain separate execution status and physical outcome: SUCCESS, FAILURE, UNKNOWN. Command completion alone is not physical success. Direct and indirect evidence remain distinguishable; neither missing nor invalid evidence implies failure.

Support authenticated or explicitly configured operator confirmation and delayed task-level confirmation, linked to the original trial, with source, observation time, arrival time, task criterion and reliability. A confirmation must actually establish the relevant physical outcome, not merely acknowledge command completion. A task-level failure with ambiguous grasp causality remains UNKNOWN for grasp outcome. Conflicting or untrusted confirmations remain unresolved; preserve audit history and reject ambiguous evidence from automatic recommendations. Define and test a versioned confirmation contract and atomic, auditable amendment mechanism; do not silently overwrite previous observations.

Direct admissible evidence or a credible independent task/operator confirmation may establish success or failure. Indirect position/velocity, potential contact or loss and short-of-stop evidence remain advisory only, even if correlated with evaluator outcomes. Invalid measurements exclude the experience from automatic recommendations. Do not expose hidden simulator ground truth, evaluator labels, scenario identifiers or future information to the policy or store. Camera and tactile implementation deferred.

**Research blocker:** there is no currently approved autonomous simulation source that establishes confirmed retention. The confirmation interface is not itself a source of evidence. Implement and test interfaces with clearly marked test fixtures; do not relabel actual unknown episodes with evaluator results. If no legitimate independent confirmation is available, automatic memory selection must fall back and comparative experiments must report that limitation. Any proposed simulated task feedback source requires separate review of observability, provenance and evaluator independence.

## 4. Retrieval (Action 4)

Structured numerical/categorical scoring, no embeddings, vector database or LLM. Filter compatibility before scoring. Separate physical hardware/backend/command semantics and sensing compatibility from policy identity. Conventional and adaptive records may match when relevant physical and sensing semantics are explicitly compatible; do not whitelist every calibration or remove compatibility checks. Cross-gripper retrieval disabled. Reject invalid/incompatible records; preserve positive, negative and unknown evidence for audit and appropriate use.

Provisional weights:

| Attribute | Weight |
|---|---:|
| Gripping width | 25% |
| Mass | 20% |
| Surface friction | 20% |
| Shape | 15% |
| Expected external load | 10% |
| Material | 5% |
| Category | 5% |

For numeric attributes use max(0, 1 - abs(a-b)/scale); categorical attributes use an explicit normalized exact match. Missing or non-comparable attributes score zero; their weight remains in the denominator. Coverage is the sum of comparable weights divided by total weight. Score and coverage remain separate from evidence reliability; similarity is not a success probability. Use comparable expected load semantics, including direction and duration where relevant; incompatible or unknown task conditions must not be treated as exact matches merely because scalar magnitude matches.

The above weights are approved as provisional, not tuned. The numerical scales used in the discussion's example (40 mm width, 200 g mass, 0.6 friction) were illustrative only. Declare fixed units and scales in a versioned development configuration before tuning. Use development scenarios only for choosing weights/scales/thresholds. No query-dependent normalization that would make scores asymmetric without explicit review.

Retrieve top five compatible experiences initially, with deterministic ordering, component scores, missing attributes, compatibility, outcome/evidence, timestamps and reasons for rejection. Use only records and confirmations available before the decision. Separate same-trial, future and evaluation data from history. Recency alone does not establish validity; reject known superseded/incompatible calibrations and unresolved contradictory evidence. Explicit expiry policy remains open.

## 5. Memory-based parameter selection (Action 5)

Memory is an optional pre-grasp selector; it does not change the adaptive state machine, feedback logic, gateway authority, recovery rules, hard effort limits, execution deadlines or adjustment budgets.

Allowed candidate fields: opening aperture, approach speed, closing speed, initial gripping effort and target holding effort, within existing validated limits and native units. If a field lacks an approved compatible bound, retain its baseline value. Do not transfer N to N·m or confuse commanded effort limits with measured force.

Approved provisional eligibility defaults:

- Minimum similarity: 0.75.
- Minimum information coverage: 0.70.
- At least three independent confirmed successful experiences among the eligible top five. Count distinct executed trials, not duplicate records or repeated confirmations of one trial; record shared conditions and do not claim statistical independence from uniqueness alone.
- Initial effort deviation: at most ±20% relative to the frozen adaptive profile for the current gripper/task, intersected with existing validated and gateway limits. This is an additional recommendation constraint, not a hardware safety guarantee.

Use an explainable similarity-weighted selection from successful parameter sets. The discussion proposed a weighted median preserving a previously tested combination; coordinate-wise medians may create untested combinations. Proposed implementation interpretation: select a weighted medoid (an actually observed compatible successful parameter tuple), with deterministic tie-breaking and explicit normalized parameter distances. Treat this interpretation and any distance/other parameter deviation bounds as provisional engineering details for review, not additional user-approved numerical thresholds. Reject rather than silently clip an incompatible tuple; no unsupported parameter changes. Failed experiences are cautionary evidence, not proof a particular parameter caused failure. If relevant confirmed failures conflict with the proposed strategy or the available evidence cannot resolve contradictions, fall back.

Pipeline:
1. Construct pre-grasp context and resolve frozen adaptive baseline.
2. Snapshot eligible history as of the decision; filter, score and rank.
3. Apply evidence, validity, similarity, coverage and support-count gates.
4. Form a candidate from confirmed successes; assess negative evidence.
5. Validate candidate jointly against existing profile semantics, parameter limits and gateway constraints.
6. Execute using the existing adaptive controller, or use its unchanged frozen profile if a gate fails.
7. Record retrieval IDs, scores, components, configuration versions, evidence, candidate and rejection/fallback reasons, final selected parameters, execution and new experience. Record confirmations separately with chronology.

Indirect evidence advisory only; no automatic parameter changes based on it. Unknown without useful evidence is diagnostic. Fallback for no/insufficient/stale/incompatible/conflicting evidence, database errors, or unsafe recommendations; do not bypass a genuine gateway or recovery failure by issuing a second command. No automatic retry, release, regrasp or policy learning. No cross-gripper transfer.

## 6. Storage and integration constraints

Retain SQLite and the existing store/recording boundaries, versioned schema, transactions, integrity checks, duplicate prevention and explicit reasoned deletion. Preserve unknown records and source evidence. No automatic deletion or retention expiry without a separately approved policy. Distinguish record time from trial and confirmation time. Ensure retrieval cannot see evidence that arrived after the selection timestamp. Keep memory optional; database failure cannot prevent the default controller from operating when otherwise ready. Existing recording-disabled behaviour must remain reproducible.

## 7. Validation and research safeguards

- Unit tests for declared/missing attributes, source validation, units, migrations, delayed/duplicate/conflicting confirmations, historical as-of retrieval, compatible/incompatible policy and hardware configurations, missing-feature scoring, deterministic ties, minimum thresholds, negative evidence, candidate bounds, unknown-only history, and unavailable database fallback.
- Synthetic confirmed fixtures may verify functionality, but are not real experimental evidence or training data for reported performance.
- Integration tests for both grippers through ROS 2, unchanged default adaptive behaviour on fallback, gateway arbitration, audit records, and no evaluator leakage.
- Preserve historical conventional/adaptive configurations and criterion v2; if inputs or task feedback change, give all comparator policies equivalent admissible context and limits and rerun a separately versioned comparator as needed.
- Tune only on development; predeclare the history population, ordering, confirmation source, update rules, frozen selection configuration and metrics. Keep validation distinct and reserved evaluation untouched until the final approved experiment. Do not build a memory library from future or reserved evaluation outcomes. Distinguish fixed-history evaluation from online learning if both are later studied.
- Compare paired conventional, adaptive and memory-aware runs on retention, invalid trials (include total denominators), execution failures, duration, effort, displacement, interventions and fallback frequency. Report memory activation and benefit conditional on activation as descriptive, alongside all-trial results. Consider a matched fixed-parameter comparator to separate better static tuning from experience-specific benefit. Never claim improvement from synthetic fixtures or from fallback alone.
- No model corrections, baseline refreezing, new hardware claims, slip/hold/stop capability claims or evaluator changes without separate review. Known Franka joint-limit and timing limitations remain documented.
- One meaningful task per commit, no history rewriting, preserve human author identity, no AI attribution trailers/footers, no unapproved merge. CI and independent review before integration.

## 8. Approval and outstanding decisions

Actions 2, 3, 4 and 5 approved by project owner on 2026-12-14, including the 75%/70%/3/±20% eligibility defaults. Action 1 reviewed the committed 04C report. This specification consolidates those decisions; it does not assert a new code audit or completed implementation.

Outstanding: legitimate autonomous outcome confirmation source; concrete confirmation transport/authentication and amendment schema; fixed numerical distance scales; medoid implementation details and other parameter bounds; stale/expiry policy; experimental history protocol and evaluation freeze. Resolve these explicitly where necessary; independent implementation tasks may proceed, but do not claim autonomous memory benefit until the evidence blocker is resolved.

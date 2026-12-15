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

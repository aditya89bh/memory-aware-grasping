# E1: development tasks, repetitions 1 and 2 (06A)

Executed 2026-12-15, 09:24:23Z to 10:11:51Z, under the frozen E1 manifest
(`../frozen/experiment_manifest.json`, content SHA-256 `e1fba6ee…5619`),
unchanged since 05F. The run used a detached worktree at `9c59d8e`, whose
code trees equal the manifest's. The approval is
`../approval_06A_E1.yaml` (06A scope item 1). `experiment.py` verified the
manifest, both histories and the eligibility policy before the first trial
and again after the last.

| | Franka Hand | Robotiq 2F-85 |
|---|---:|---:|
| Planned pairs (15 objects × 4 loads × repetitions 1, 2) | 120 | 120 |
| Trials (4 policies) | 480 | 480 |
| Complete pairs | 120 | 120 |
| Launch groups | 15 | 15 |
| Relaunches | 8 | 0 |
| Recorded problems | 9 | 0 |
| Matched comparator effort (baseline) | 22 N (20 N) | 2.5 N·m (2.5 N·m) |
| Process exit | 0 | 0 |

All nine Franka problems have the form "release refused: no current
aperture observation (out_of_range …)". Each follows a trial in which the
object left the fingers and the fingers closed past their joint range: the
eight conventional `down_10n` losses and the one
`adaptive_matched_fixed` invalid evaluation. The runner relaunched the
simulation, as designed, and lost no trial.

The analysis is `comparative.md` (tables) and `comparative.json` (every
number), produced by `benchmarks/memory_aware_experiment/comparative.py`;
reproduction is in `docs/architecture/comparative-evaluation-06A.md`.
Interpretation is in the same report.

## Contents

* `E1/<gripper>/experiment.json`: plan, groups, per-run problems and
  relaunches, and the manifest and history hashes.
* `E1/<gripper>/matched_choice.json`: the comparator's choice, made once
  before the first trial.
* `E1/<gripper>/<policy>/<object>/`:
  * `application.jsonl.gz`, `evaluation_v2.jsonl`, `load.jsonl`, `run.json`;
  * `memory_decisions.jsonl.gz` (memory_aware only);
  * `launch.log.gz`.
* `franka_hand.out.gz`, `robotiq_2f85.out.gz`: console logs.
* `started`, `finished`, `progress`.

Large text files are gzipped; the analysis reads them as they are. The
per-run `evaluation.sqlite` stores (evaluator scratch databases, 50 MB in
total) are not committed. Every value they hold is also in
`evaluation_v2.jsonl`.

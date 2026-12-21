# E2: the eight validation objects, all repetitions (06A)

Executed 2026-12-15, 10:13:12Z to 10:50:11Z, under the versioned E2
manifest (`../frozen_E2/experiment_manifest.json`, content SHA-256
`cf5e11f4…0bcc1`). The run used task inputs v2.0.0
(`benchmarks/experience_collection/task_inputs_v2.yaml`, `20388373…f2f5`),
from a detached worktree at `03a097c`, whose code trees equal the
manifest's. The approval is `../approval_06A_E2.yaml` (06A scope item 8).
It was granted after the manifest verified and the task-input, manifest
and supervision-leakage tests passed (33). `experiment.py` verified the
manifest, the task inputs, both histories and the eligibility policy
before the first trial and again after the last.

| | Franka Hand | Robotiq 2F-85 |
|---|---:|---:|
| Planned pairs (8 objects × 4 loads × repetitions 0, 1, 2) | 96 | 96 |
| Trials (4 policies) | 384 | 384 |
| Complete pairs | 96 | 96 |
| Launch groups | 8 | 8 |
| Relaunches | 9 | 0 |
| Recorded problems | 10 | 0 |
| Matched comparator effort (baseline) | 22 N (20 N) | 2.5 N·m (2.5 N·m) |
| Process exit | 0 | 0 |

All ten Franka problems are "release refused: no current aperture
observation (out_of_range …)", recorded after the object left the fingers
and the fingers closed past their joint range:

* six conventional `down_10n` losses (`box_s050_h050_m0300_f050`,
  `cyl_s025_h060_m0050_f050`);
* four `diag_s040_h050_m0100_f080` repetition-2 trials.

The runner relaunched, as designed, and lost no trial.

The analysis is `comparative.md` (tables) and `comparative.json` (every
number); the interpretation is in
`docs/architecture/comparative-evaluation-06A.md`. The layout matches
`../E1/README.md`: large text files gzipped, evaluator scratch databases
(`evaluation.sqlite`) omitted, every value they hold in
`evaluation_v2.jsonl`.

# Simulation-supervised experience collection v1: database report (C09)

This report covers the full development collection recorded in
`results/experience_collection/sim_supervised_v1/` (commit `7176f62`). The
machine-readable form is `sim_supervised_v1/report.json`, produced by
`benchmarks/experience_collection/supervised_report.py`.

These outcomes are **simulation-supervised**. They come from labels that the
offline MuJoCo evaluator assigns under retention criterion v2 after a trial
ends. They are not autonomous physical-world experience. The application
outcome, which is what the running controller itself could observe, is
`unknown` for every trial. It stays `unknown` in the database, and labelling
does not change it (check `application_outcomes_unchanged`).

## Provenance

| Item | Value |
|---|---|
| Collection configuration | `experience_collection_sim_supervised.yaml` 1.0.0, mode `simulation-supervised`, sha256 `d7ffd5c5d986…c131` |
| Adaptive controllers | 1.0.0, sha256 `fb8678f0ab15…e6f9` |
| Memory selection | 1.0.0, sha256 `cd1e70bdd7c6…e3fe` |
| Task inputs | 1.0.0, sha256 `8629d5a831b2…598d` |
| Scenarios | `experimental_scenarios_v2.yaml`, sha256 `da5ca32f5426…237b` |
| Software | `e628a30`, `tree_modified: false` (clean worktree) |
| Labelling | `offline-supervision/1`, label schema `offline-supervisory-label/1`, source `offline-mujoco-evaluator`, criterion `evaluator-retention/2` |
| Plan | 60 development scenarios (15 objects × 4 load conditions, repetition 0) × 5 initial efforts per gripper; seed 2026 |
| Efforts | Franka Hand 16/18/20/22/24 N; Robotiq 2F-85 2.0/2.25/2.5/2.75/3.0 N·m |

## Totals

| | Franka Hand | Robotiq 2F-85 | Total |
|---|---:|---:|---:|
| Planned trials | 300 | 300 | 600 |
| Attempts (including interrupted) | 301 | 301 | 602 |
| Application records | 300 | 300 | 600 |
| Offline evaluations | 300 | 300 | 600 |
| Stored experiences | 295 | 300 | 595 |
| Supervisory labels stored (one per experience) | 295 | 300 | 595 |
| Usable labels (valid evaluation) | 292 | 294 | 586 |
| Supervised success (retained) | 290 | 259 | 549 |
| Supervised failure | 2 | 35 | 37 |
| Invalid evaluation (label `invalid`, never usable) | 3 | 6 | 9 |
| Application outcome `unknown` | 295 | 300 | 595 |
| Eligible (usable label, within the ±20 % band) | 292 | 294 | 586 |
| Labelling rejections | 5 | 0 | 5 |

Each experience is counted once. Invalid evaluations are stored as labels with
outcome `invalid` (`evaluation_valid` false) so that the record is complete.
They are never usable and never eligible. All 595 stored experiences lie within the ±20 % band
around the frozen baseline effort (20 N and 2.5 N·m), because the effort grid
covers exactly that band.

## Rejections, problems and replacements

**Five Franka trials were not stored (`not_recorded`).** The experience
recorder refused each one. The reason is logged in `franka_hand.out`:

| Trial | Why the recorder refused it | Offline evaluation |
|---|---|---|
| `cyl_s040_h060_m0050_f050-…-down_2n5-e24` | no resolved grasp command: the grasp aborted on 11 consecutive unusable observations (fingers beyond the joint range) | invalid: grasp peak speed 3.04 m/s > 2.5 |
| `cyl_s040_h060_m0050_f050-…-down_10n-e18` | same | invalid: grasp peak speed 5.10 m/s > 2.5 |
| `cyl_s040_h060_m0050_f050-…-lateral_2n5-e20` | same | invalid: grasp peak speed 6.29 m/s > 2.5 |
| `cyl_s040_h060_m0050_f050-…-lateral_2n5-e24` | same | invalid: grasp peak speed 3.56 m/s > 2.5 |
| `cyl_s040_h060_m0250_f050-…-down_2n5-e22` | malformed record: the application classified a failure (fingers fully closed, "nothing is between them") from aperture evidence alone, and the experience contract requires a direct, measured retention measurement for a recorded failure | invalid: grasp peak speed 3.96 m/s > 2.5 |

The labelling step rejected each of these with the reason `no stored
experience for the trial`. The evaluator independently judged all five
simulations non-physical. The four aborted trials and one stored trial
(`cyl_s040_h060_m0050_f050-…-down_5n-e20`, stored with an `invalid` label)
also reported "release refused: no current aperture observation" as a run
problem. The release was refused because the finger joints were reported
beyond their range. The fifth refusal shows the recording contract working as
designed: an application-observed failure that rests on indirect evidence is
not remembered. These trials are kept unchanged and were not rerun.

In total, the evaluator marks 8 Franka trials invalid. Five of them were not
stored, and three were stored with an `invalid` label:
`cyl_s040_h060_m0050_f050` `down_5n-e20` and `down_10n-e20`, and
`cyl_s040_h060_m0250_f050` `down_2n5-e18`.

**Robotiq invalid evaluations (6, stored with an `invalid` label):** all six are on
`cyl_s025_h060_m0050_f100`. None of them was refused at runtime.

**Replacements.** A worker restart interrupted one trial per gripper. On
resume, each interrupted trial was run again from the start. The rerun is
logged as a replacement in `run.json` and `runs.jsonl`, and `attempts.jsonl`
keeps both attempts:

- `v2-franka_hand-box_s030_h050_m0300_f100-r0-lateral_2n5-e22`
- `v2-robotiq_2f85-box_s050_h050_m0080_f050-r0-down_2n5-e2`

No other trial was rerun, and no trial was run selectively.

## Distributions (supervisory outcome of stored experiences)

### By category

| Category | Franka success | Franka failure | Franka invalid | Robotiq success | Robotiq failure | Robotiq invalid |
|---|---:|---:|---:|---:|---:|---:|
| small | 190 | 2 | 3 | 159 | 35 | 6 |
| medium | 80 | 0 | 0 | 80 | 0 | 0 |
| large | 20 | 0 | 0 | 20 | 0 | 0 |

### By load condition

| Condition | Franka S/F/I | Robotiq S/F/I |
|---|---|---|
| down_2n5 | 72 / 0 / 1 | 65 / 8 / 2 |
| down_5n | 74 / 0 / 1 | 64 / 9 / 2 |
| down_10n | 71 / 2 / 1 | 65 / 9 / 1 |
| lateral_2n5 | 73 / 0 / 0 | 65 / 9 / 1 |

### By initial effort

| Franka effort | S/F/I | Robotiq effort | S/F/I |
|---|---|---|---|
| 16 N | 59 / 1 / 0 | 2.0 N·m | 52 / 8 / 0 |
| 18 N | 57 / 1 / 1 | 2.25 N·m | 52 / 7 / 1 |
| 20 N | 57 / 0 / 2 | 2.5 N·m | 52 / 4 / 4 |
| 22 N | 59 / 0 / 0 | 2.75 N·m | 52 / 7 / 1 |
| 24 N | 58 / 0 / 0 | 3.0 N·m | 51 / 9 / 0 |

Supervisory failures by evaluator classification: Franka has 2
`excessive_displacement`. Robotiq has 23 `excessive_displacement`, 10
`lost_during_grasp` and 2 `lost_during_load`.

## Integrity checks

Every check in `supervised_report.py` passed for both grippers:

- SQLite integrity;
- labels verified against the joined record and evaluation hashes;
- no duplicate records, and only planned trials;
- one audit row per trial;
- every experience comes from a record and is audited;
- every label names a stored experience, with one label per experience;
- no evaluator keys are stored in experiences;
- application outcomes are unchanged.

## Reproduction

```bash
cd results/experience_collection/sim_supervised_v1
for g in franka_hand robotiq_2f85; do gunzip -kf $g/application.jsonl.gz $g/experience.sqlite.gz; done
cd -
python benchmarks/experience_collection/supervised_report.py \
  --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml \
  --output results/experience_collection/sim_supervised_v1 \
  --json results/experience_collection/sim_supervised_v1/report.json
```

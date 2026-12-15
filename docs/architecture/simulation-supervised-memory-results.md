# Simulation-supervised experience memory: results (05E–05F)

Branch `engineering/software-only-memory-activation`. The scope and the
architecture decision are in
[ADR 0006](0006-software-only-simulation-supervised-memory.md) and
[software-only-scope-correction.md](software-only-scope-correction.md).

**The method is simulation-supervised experience learning. It is not
autonomous physical-world experience collection.** The grippers and the
controllers are unchanged, and no sensor was added. After a trial ends, an
offline MuJoCo evaluator applies retention criterion v2 and labels the
trial. Those labels become historical supervision for later decisions. No
evaluator data from the current trial ever reaches a running controller.
On hardware, the application outcome of every trial in this work would
still be `unknown`.

## 1. Pipeline

1. **Collect (C06–C08).** The frozen adaptive controller runs 60
   development scenarios (15 objects × 4 load conditions, repetition 0) at
   5 initial efforts across the ±20 % band, for each gripper: 600 trials.
   The application record, and the experience built from it, carry only
   what the controller observed.
2. **Label offline (C03, C04).** `benchmarks/experience_collection/labelling.py`
   joins each application record to its evaluator row and verifies both
   hashes. It writes one `offline-supervisory-label/1` per stored experience
   into the separate, append-only `supervisory_labels` table (database
   schema 6), together with the audit file `labelling.jsonl`. Experiences
   and application outcomes are never modified. Invalid evaluations are
   stored with outcome `invalid` and are never usable.
3. **Guard against leakage (C05).** As-of reading attaches a label only when
   the label was both stored and generated before the decision time. It
   never attaches a label to the current trial, to a trial that finished
   later, or to an experience stored later. An AST scan forbids evaluator
   files, topics and packages anywhere in the runtime package.
4. **Decide (C11, C12).** The eligibility policy
   `memory-eligibility/2+sim-supervised` (frozen; it pins memory selection
   1.0.0) adds two evidence classes, `supervised_success` and
   `supervised_failure`. The selection gates, weights, k, medoid rule and
   constraints are unchanged:
   - similarity ≥ 0.75;
   - coverage ≥ 0.70;
   - ≥ 3 successes;
   - k = 5;
   - ±20 % band.
5. **Freeze (C14).** Both histories are frozen and read-only. An immutable
   experiment manifest hashes the histories, the raw records, every
   configuration, the scenarios, the task inputs and the code trees.
   `experiment.py run` refuses an approved E1 or E2 run unless the manifest
   verifies.

## 2. Collection (C07–C09)

The pilot of record, `sim_supervised_pilot_2`, labelled 20 of 20 trials and
passed every check. The first pilot is kept in `sim_supervised_pilot`. Full
collection is in `results/experience_collection/sim_supervised_v1`. The
report is `SIM_SUPERVISED_V1_REPORT.md`.

| | Franka Hand | Robotiq 2F-85 |
|---|---:|---:|
| Application records | 300 | 300 |
| Stored experiences | 295 | 300 |
| Supervised success / failure / invalid | 290 / 2 / 3 | 259 / 35 / 6 |
| Usable labels (eligible, all inside the band) | 292 | 294 |
| Application outcome | `unknown` × 295 | `unknown` × 300 |

The recorder refused five Franka trials:

- four aborted on unusable observations, with the fingers beyond the
  joint range;
- one was an application-classified failure that rested on aperture
  evidence alone, which the experience contract does not record.

The evaluator judged all five non-physical. One trial per gripper was
interrupted by a worker restart and re-run once. Both attempts are logged.
No trial was run selectively. Every integrity check passed for both
grippers.

## 3. Database quality (C10)

The supervised outcome hardly depends on effort within the ±20 % band:

| | Franka | Robotiq |
|---|---:|---:|
| Unanimous success | 56 | 51 |
| Unanimous failure | 0 | 4 |
| Effort-dependent | 1 | 1 |
| Containing an invalid evaluation | 3 | 4 |

The values count tasks, out of 60 per gripper. Robotiq failures are
object-level: `cyl_s025` and `sph_s040` fail at every effort. `material` is
unavailable for every object, and `friction` is unavailable for two
objects. See `SIM_SUPERVISED_V1_QUALITY.md`.

## 4. Activation and readiness (C12, C13)

Results on 60 development queries per gripper, from
`results/memory_aware_experiment/readiness/`:

| | Franka | Robotiq |
|---|---:|---:|
| Recommending, policy 1 (confirmed outcomes only) | 0 / 60 | 0 / 60 |
| Recommending, supervised policy | 59 / 60 | 52 / 60 |
| Differs from the frozen baseline | 4 / 60 | 1 / 60 |
| Fallbacks | 1 (conflicting negative evidence) | 8 (insufficient evidence) |

- **Memory activates only through simulation supervision.**
- **Memory rarely changes the effort.** Where every effort succeeds, the
  medoid is the baseline.
- **The Franka changes come from missing data, not from evidence.** All four
  are on `cyl_s040_h060_m0050_f050`, whose invalid or unstored trials move
  the medoid.
- **The one effort-dependent Franka task falls back.** Its comparable
  failures are conflicting negative evidence.
- **Robotiq falls back where nothing succeeds.** This covers the two objects
  that fail at every effort.
- **The queries are in-sample.** E1 reuses the same development tasks, and
  placement is not a similarity attribute, so E1 is expected to reproduce
  these decisions. E2 is the out-of-sample condition.

## 5. Matched comparator (C15)

The 05B rule is unchanged: the highest success share over all stored
experiences at a grid value, with ties going to the value closest to the
baseline, then to the lower value. Successes are counted as the
memory-aware arm counts them.

- **Franka Hand: 22 N.** 22 N and 24 N tie at 1.0, and 20 N reaches 57/59.
  The two shortfalls at 20 N are invalid evaluations, not failures.
- **Robotiq 2F-85: 2.5 N·m.** Four values tie at 52/60, and the baseline
  wins the tie.

With confirmed evidence only, both grippers would get the baseline. See
`results/memory_aware_experiment/matched_comparator/`.

## 6. Demonstration (C16)

The demo is four ROS 2 + MuJoCo trials, in
`results/memory_aware_demo/sim_supervised/`:

| Gripper | Case | Decision | Executed effort | Application | Evaluator (separate) |
|---|---|---|---|---|---|
| Franka | retrieval | memory, 5 supervised successes | 20 N | unknown | retained |
| Franka | fallback | conflicting negative evidence | 20 N | unknown | retained |
| Robotiq | retrieval | memory, 4 successes | 2.25 N·m (baseline 2.5) | unknown | retained |
| Robotiq | fallback | insufficient evidence | 2.5 N·m | unknown | excessive displacement |

The Robotiq fallback shows why supervision is needed. The fingers end about
2 mm apart, but the application cannot conclude a failure from an estimated
aperture alone.

## 7. Frozen inputs (C14)

| Item | SHA-256 |
|---|---|
| Franka history | `bd0bae439196ff0b850ea936563746dd7019dc3a28eb5a40b8aef22b132abcf5` |
| Robotiq history | `96e0fff4f5f4439d098fcdbfa667109d58fc22d021d76fa00e382acf7cdd5b30` |
| Experiment manifest (content) | `e1fba6ee4d6271cf135001ab4d13f3311dfb6971a60a153f2983f3d252ef5619` |
| Collection and labelling config 1.0.0 | `d7ffd5c5d9862182fa564ef7b6029efdfe6d4222bc241f92b141ea5deb97c131` |
| Eligibility policy `memory-eligibility/2+sim-supervised` | `923bc4aecbb18eacdea511887d6cdbf88ca5c062ccb136c0b710bca9330d0d70` |
| Memory selection 1.0.0 | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| Adaptive controllers 1.0.0 | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| Task inputs 1.0.0 | `8629d5a831b2d61c3b29aad244f68bd5849fe0a9dd7424b0fcca0cede7f9598d` |
| Scenarios v2 | `da5ca32f54264e1b6a7f32b19bbc407fdbaff16c84fb20ccc658d4bc6bb3237b` |

The raw records, the labelling code and the code trees are listed in
`results/memory_aware_experiment/frozen/README.md`.

## 8. Limitations

1. **The supervision is simulation, not hardware.** The labels inherit
   MuJoCo's contact model and criterion v2. Nothing here says the
   recommended efforts transfer to physical grippers.
2. **The effort band carries little information.** On these 60 development
   tasks, the success-maximising effort inside ±20 % is almost always "any".
   Memory's expected effect on retention in E1 is therefore small. Any
   difference between the arms will come mostly from the comparator's fixed
   22 N on Franka and from the few changed decisions.
3. **Invalid evaluations shape decisions.** Through the medoid and through
   the comparator's denominator, non-physical simulations on light
   cylinders move recommendations without any evidence of failure.
4. **E1 is in-sample.** Its decisions are expected to replay the readiness
   decisions. Only E2 tests generalisation to unseen objects.
5. **Single repetition and placement.** Each history holds repetition 0
   only.
6. **Application outcomes stay unknown.** Memory cannot learn from its own
   evaluation trials without the offline labelling step. That is by design:
   evaluation trials are never written to the history.

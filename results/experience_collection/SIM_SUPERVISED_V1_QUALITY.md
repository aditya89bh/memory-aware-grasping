# Simulation-supervised experience collection v1: quality analysis (C10)

This analysis covers the 595 stored experiences of the v1 collection (see
`SIM_SUPERVISED_V1_REPORT.md`). The per-gripper output of
`benchmarks/experience_collection/quality.py` is in
`sim_supervised_v1/<gripper>/quality.json`. The collection design and the
thresholds were not changed in response to anything below. These are findings
for the reader, not grounds for redesign.

## Coverage and duplication

| | Franka Hand | Robotiq 2F-85 |
|---|---|---|
| Objects | 15 | 15 |
| Tasks (object × load condition) | 60 | 60 |
| Experiences per task | 5 for 56 tasks; 4 for 3; 3 for 1 | 5 for all 60 |
| Categories (small/medium/large) | 195 / 80 / 20 | 200 / 80 / 20 |
| Distinct feature vectors | 60 | 60 |
| Exact duplicates (features and effort) | 0 | 0 |
| Within the ±20 % effort band | 295 / 295 | 300 / 300 |

The four Franka tasks with fewer than five experiences are the result of the
five trials that were not stored: `cyl_s040_h060_m0050_f050` under lateral_2n5
(3 experiences), down_2n5 and down_10n (4 each), and `cyl_s040_h060_m0250_f050`
under down_2n5 (4).

**Feature availability.** `grip_width_m`, `mass_kg`, `shape`, `expected_load`
and `category` are present on every experience. `friction` is present on 86 %
(Franka) and 87 % (Robotiq): task inputs 1.0.0 give no friction value for two
of the 15 objects (`cylinder_d30` and `cylinder_d70`), so it is unavailable
for their experiences. `material` is absent from every experience, because the
software-only scope adds no sensor or input that provides it. Similarity is
therefore computed over the available dimensions only, as memory selection
1.0.0 specifies.

## Outcome structure within tasks

This is the most consequential finding. For each task, the five initial
efforts span the whole ±20 % band. The supervised outcome almost never
depends on the effort within that band:

| | Franka Hand | Robotiq 2F-85 |
|---|---:|---:|
| Unanimous success across efforts | 56 | 51 |
| Unanimous failure | 0 | 4 |
| Mixed success and failure (effort-dependent) | 1 | 1 |
| Containing an invalid evaluation | 3 | 4 |
| Supervised success share of valid labels | 99.3 % | 88.1 % |

The non-unanimous tasks are listed below. R = retained, X = excessive
displacement, LG/LL = lost during grasp/load, I = invalid, `–` = not stored.

**Franka Hand** (16, 18, 20, 22, 24 N)

| Task | 16 | 18 | 20 | 22 | 24 |
|---|---|---|---|---|---|
| box_s030_h050_m0300_f050, down_10n | X | X | R | R | R |
| cyl_s040_h060_m0050_f050, down_10n | R | –(I) | I | R | R |
| cyl_s040_h060_m0050_f050, down_2n5 | R | R | R | R | –(I) |
| cyl_s040_h060_m0050_f050, down_5n | R | R | I | R | R |
| cyl_s040_h060_m0050_f050, lateral_2n5 | R | R | –(I) | R | –(I) |
| cyl_s040_h060_m0250_f050, down_2n5 | R | I | R | –(I) | R |

**Robotiq 2F-85** (2.0, 2.25, 2.5, 2.75, 3.0 N·m)

| Task | 2.0 | 2.25 | 2.5 | 2.75 | 3.0 |
|---|---|---|---|---|---|
| cyl_s025_h060_m0050_f100, down_10n | LG | X | I | LG | LG |
| cyl_s025_h060_m0050_f100, down_2n5 | LG | I | I | X | LG |
| cyl_s025_h060_m0050_f100, down_5n | LG | LG | I | I | LG |
| cyl_s025_h060_m0050_f100, lateral_2n5 | LG | LG | I | LG | X |
| sph_s040_h040_m0100_f080, all four conditions | X | X | X | X | X |
| tall_s035_h070_m0150_f070, down_5n | R | R | R | R | LL |

Consequences:

1. **Only one task per gripper has an effort-dependent outcome.** For the
   Franka heavy box under 10 N downward load, efforts of 20 N and above retain
   the object and lower efforts do not. The baseline effort (20 N) already
   retains it. For the Robotiq `tall_s035` under 5 N, the highest effort is the
   only failure.
2. **The other Robotiq failures are object-level, not effort-level.**
   `cyl_s025` (25 mm, 50 g) and `sph_s040` fail at every effort in the band.
   No effort that memory may select (±20 %) avoids them. Memory can only
   supply negative evidence and fall back.
3. **Expected effect on activation.** When every effort in a neighbourhood
   succeeds, the medoid of the successful efforts is the centre of the grid,
   which is the baseline effort. Memory will therefore usually recommend the
   baseline, or abstain. It will rarely change the commanded effort. This
   limitation is in the data. It is not a defect to be tuned away, and C13
   measures it directly.
4. **Invalid evaluations cluster.** The evaluator judges 6 of the 20 trials
   on `cyl_s040_h060_m0050_f050` (Franka; four of them aborted at runtime and
   were not stored) and 6 of the 20 on `cyl_s025_h060_m0050_f100`
   (Robotiq) non-physical. Both are small 50 g cylinders. The remaining two
   Franka invalid evaluations are on `cyl_s040_h060_m0250_f050`; one of them
   was not stored. Invalid
   evaluations are stored with an `invalid` label and are never usable or
   eligible.

## Selection bias

Recorded by `quality.py`:

- development split only (no validation or reserved objects);
- placement repetition 0 only;
- one adaptive configuration; only the initial effort varies (5 grid values);
- outcomes are simulation supervision (MuJoCo, criterion v2), not hardware;
- the application outcome is unknown for every trial without an observation.

In addition, the effort grid is confined to the ±20 % band that memory
selection 1.0.0 allows. The database therefore contains no evidence about
efforts outside the band. This is by design.

## Reproduction

```bash
python benchmarks/experience_collection/quality.py \
  --config ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml \
  --directory results/experience_collection/sim_supervised_v1/franka_hand \
  --json results/experience_collection/sim_supervised_v1/franka_hand/quality.json
```

Run the same command for `robotiq_2f85`, after decompressing the database as
described in the C09 report.

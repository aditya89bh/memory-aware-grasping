# Memory readiness on development queries (05F C13)

`benchmarks/experience_collection/readiness.py` asks the memory advisor for a
recommendation on each of the 60 distinct development tasks (object × load
condition) per gripper. It reads the frozen v1 histories
(`results/experience_collection/sim_supervised_v1/<gripper>/experience.sqlite`,
SHA-256 `bd0bae439196ff0b…` and `96e0fff4f5f4439d…`) read-only, with memory
selection 1.0.0 unchanged:

- similarity ≥ 0.75;
- coverage ≥ 0.70;
- ≥ 3 successes;
- k = 5;
- ±20 % effort band.

Nothing is executed and no decision is logged.

| File | Policy |
|---|---|
| `policy1.json` / `.txt` | `memory-eligibility/1`: only confirmed outcomes count |
| `supervised.json` / `.txt` | `memory-eligibility/2+sim-supervised`: offline supervisory labels also count |

## Results

| | Franka, policy 1 | Franka, supervised | Robotiq, policy 1 | Robotiq, supervised |
|---|---:|---:|---:|---:|
| Queries | 60 | 60 | 60 | 60 |
| Recommending from memory | 0 | 59 (98.3 %) | 0 | 52 (86.7 %) |
| Falling back to the frozen baseline | 60 | 1 | 60 | 8 |
| Recommendation differs from the frozen baseline | 0 | 4 (6.7 %) | 0 | 1 (1.7 %) |
| Recommended efforts | – | 18 N ×2, 20 N ×55, 22 N ×2 | – | 2.25 ×1, 2.5 ×51 |

Under policy 1, every one of the 600 retrieved candidates is rejected, almost
all with "no confirmed outcome (unknown)". No application outcome is ever
observed, so memory cannot activate without the supervisory labels. Under the
supervised policy, the retrieved top-5 candidates per gripper fall into these
roles:

| Role | Franka | Robotiq |
|---|---:|---:|
| Supporting | 293 | 259 |
| Negative | 2 | 15 |
| Rejected: indirect evidence only | 4 | 24 |
| Rejected: invalid evaluation | 1 | 2 |

Top-k similarity and coverage lie between 0.75 and 0.95, with a median of
0.95. The 0.95 ceiling arises because `material` is unavailable for every
object, which costs 5 %. The 0.75 floor applies to `cylinder_d30` and
`cylinder_d70`, which have no friction value either.

### Every decision that is not "memory, same as the baseline"

| Gripper | Task | Decision | Reason |
|---|---|---|---|
| Franka | box_s030_h050_m0300_f050, down_10n | fallback, 20 N | conflicting negative evidence (failures at 16 and 18 N) |
| Franka | cyl_s040_h060_m0050_f050, down_10n | memory, 22 N | 3 successes (16, 22, 24 N) |
| Franka | cyl_s040_h060_m0050_f050, down_2n5 | memory, 18 N | 4 successes (16–22 N) |
| Franka | cyl_s040_h060_m0050_f050, down_5n | memory, 18 N | 4 successes (16, 18, 22, 24 N) |
| Franka | cyl_s040_h060_m0050_f050, lateral_2n5 | memory, 22 N | 5 successes: 16, 18 and 22 N of this task, plus 22 and 24 N of the same object under down_10n (similarity 0.85) |
| Robotiq | cyl_s025_h060_m0050_f100, all 4 conditions | fallback, 2.5 N·m | insufficient evidence: no successes |
| Robotiq | sph_s040_h040_m0100_f080, all 4 conditions | fallback, 2.5 N·m | insufficient evidence: no successes |
| Robotiq | tall_s035_h070_m0150_f070, down_5n | memory, 2.25 N·m | 4 successes (2.0–2.75); 3.0 failed |

## Interpretation and limitations

These points are reported as they stand. No threshold was changed.

1. **Memory activates only through simulation supervision.** With confirmed
   outcomes alone (policy 1), it never recommends. This is the expected
   consequence of the software-only scope: the application cannot observe
   retention.
2. **Memory rarely changes the commanded effort.** It changes 4 of 60 Franka
   and 1 of 60 Robotiq decisions. As the quality analysis (C10) predicted,
   almost every task succeeds at every effort in the band, so the medoid of
   the successful efforts is the baseline.
3. **The Franka changes come from missing trials, not from a failure at the
   baseline.** All four concern `cyl_s040_h060_m0050_f050`. There, one or two
   efforts per task were invalid evaluations or were not stored, which
   removes them from the successes and moves the medoid. For example, under
   down_2n5 the 24 N trial is missing, and the medoid of the four successes
   (16–22 N) is 18 N. No retrieved experience shows a failure on this
   object. The evaluator judged the missing trials non-physical.
4. **The one task with effort-dependent outcomes leads to a fallback.**
   Franka `box_s030_h050_m0300_f050` under 10 N fails at 16 and 18 N and
   retains at 20 N and above. The two failures are comparable negative
   evidence, so memory falls back to the baseline, 20 N. The baseline
   already retains this object.
5. **Robotiq fallbacks cover the objects that fail at every effort.** For
   these objects, memory correctly declines to recommend. No effort in the
   band is supported.
6. **These queries are in-sample.** Each development query retrieves the
   history's own repetition-0 trials of the same task. Placement is not a
   similarity attribute. E1 runs the same development tasks at repetitions
   1 and 2, so its memory decisions are expected to equal those above. E2
   (validation objects) is the out-of-sample condition.

## Reproduction

```bash
python benchmarks/experience_collection/readiness.py \
  --history results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite \
  --history results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite \
  --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml \
  --json results/memory_aware_experiment/readiness/supervised.json
```

Omit `--eligibility-policy` to get `policy1.json`.

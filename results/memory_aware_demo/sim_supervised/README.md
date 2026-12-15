# End-to-end simulation-supervised memory demo (05F C16)

Four real ROS 2 + MuJoCo trials. In each one, the benchmark's `memory_aware`
policy decides the grasp from a frozen v1 history, executes it, and records
the outcome. Each gripper gets one memory retrieval and one fallback. The
policy reads:

- the frozen per-gripper history (`results/experience_collection/sim_supervised_v1/<gripper>/experience.sqlite`, read-only and verified);
- the eligibility policy `memory-eligibility/2+sim-supervised`;
- memory selection 1.0.0;
- task inputs 1.0.0.

The tasks are development repetition-0 scenarios. They are therefore
in-sample, and the history already holds the same task's trials. This
demonstrates the pipeline. It is not evidence of improvement.

| Gripper | Case | Task | Decision | Initial effort (baseline) | Executed grasp effort | Application outcome | Offline evaluation (kept separate) |
|---|---|---|---|---|---|---|---|
| Franka Hand | retrieval | cyl_s060_h060_m0250_f100, down 5 N | memory: 5 supervised successes among the top 5; medoid tuple exp-91ea027c | 20 N (20 N) | 20 N | unknown | retained |
| Franka Hand | fallback | box_s030_h050_m0300_f050, down 10 N | fallback: conflicting negative evidence (2 supervised failures among the top 5) | 20 N (20 N) | 20 N | unknown | retained |
| Robotiq 2F-85 | retrieval | tall_s035_h070_m0150_f070, down 5 N | memory: 4 supervised successes, 1 rejected (indirect evidence only); medoid tuple exp-57c0891b | **2.25 N·m** (2.5 N·m) | 2.25 N·m | unknown | retained |
| Robotiq 2F-85 | fallback | sph_s040_h040_m0100_f080, down 5 N | fallback: insufficient evidence (0 successes; 3 supervised failures, 2 rejected) | 2.5 N·m (2.5 N·m) | 2.5 N·m | unknown | excessive displacement |

Retrieved similarity and coverage are 0.95 for every candidate. Every
attribute matches except `material`, which is unavailable everywhere.

## What each trial shows

`summary.json` holds, for each trial:

- **Observations:** the application's own aperture samples only. These are
  measured on Franka (89–91 samples) and estimated on Robotiq (6–92
  samples).
- **Context:** the declared task inputs (object and environment) used as the
  query.
- **Retrieved experiences:** id, similarity, coverage, eligibility role and
  evidence class (`supervised_success`, `supervised_failure`, or rejected
  with reason).
- **Decision:** source (`memory` or `adaptive_frozen`), reasons, selected
  initial effort, and the baseline.
- **Executed command:** the resolved grasp command's effort and speed.
- **Application outcome:** what the controller could conclude. It is
  `unknown` in all four trials, because no application evidence
  establishes retention.
- **Offline evaluation:** the MuJoCo evaluator's criterion-v2
  classification, read from `evaluation_v2.jsonl` after the trial. The
  policy never reads it.

The full audit record of each decision is in
`<gripper>/<case>/memory_decisions.jsonl`. It covers the query, the
compatibility checks, the similarity components, the eligibility entries
with supervisory label ids, the medoid candidates, the negative evidence,
the constraint checks and the configuration identities. The application
record is `application.jsonl`, the evaluator's output is `evaluation_v2.jsonl`
and `load.jsonl`, and the run record is `run.json`. The evaluation database
(`evaluation.sqlite.gz`) holds the trial's own experience and decision. Memory
never reads it.

Observations:

- **The Robotiq fallback is the case the supervision exists for.** Its last
  aperture estimate is 2 mm, and the fingers have essentially closed. The
  application still cannot conclude a failure from estimated aperture alone,
  so its outcome stays `unknown`. The evaluator classifies it as excessive
  displacement. Memory had already declined to recommend for this object,
  because its supervised history holds only failures.
- **The Robotiq retrieval is the one development task where memory changes
  the Robotiq effort** (C13). 2.25 N·m was executed and the object was
  retained. 2.5 N·m was also retained in the history, so this trial shows
  the mechanism, not a benefit.
- Two of the four `.out` files end with an `rclpy` `InvalidHandle`
  traceback from the executor's spin thread at node destruction. It occurs
  after the trial's files are written, and every run exited with status 0.
  The same message appears once in the Franka collection log.

## Reproduction

```bash
ROS_DOMAIN_ID=81 python benchmarks/adaptive_grasping/benchmark.py --policy memory_aware \
  --split development --gripper robotiq_2f85 --object tall_s035_h070_m0150_f070 \
  --load down_5n --repetitions 1 \
  --output results/memory_aware_demo/sim_supervised/robotiq_2f85/retrieval \
  --experience-db results/memory_aware_demo/sim_supervised/robotiq_2f85/retrieval/evaluation.sqlite \
  --history results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite \
  --eligibility-policy ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml \
  --task-inputs benchmarks/experience_collection/task_inputs_v1.yaml
```

The other three trials use the gripper, object and load from the table.

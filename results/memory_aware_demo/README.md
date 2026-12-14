# Memory-aware decision demo (05A C22)

`scripts/demo_memory_aware_grasping.py`: the memory-aware advisor decides,
before a grasp and for both grippers, the initial parameters of the same
declared task (category `medium`, a declared cylinder: grip width 0.04 m,
0.25 kg, ABS, friction 0.5, expected load 10 N downward) against two
histories. Decision level only: the trials themselves are run by the
memory-aware controller in the tests and in the ROS 2 node.

| gripper | history | stored | supporting | source | initial effort (baseline) |
|---|---|---|---|---|---|
| franka_hand | recorded (UNKNOWN outcomes only) | 8 | 0 | adaptive_frozen | 20.0 (20.0) N |
| franka_hand | SYNTHETIC confirmed (labelled fixture) | 3 | 3 | memory | 22.0 (20.0) N |
| robotiq_2f85 | recorded (UNKNOWN outcomes only) | 8 | 0 | adaptive_frozen | 2.5 (2.5) N*m |
| robotiq_2f85 | SYNTHETIC confirmed (labelled fixture) | 3 | 3 | memory | 2.75 (2.5) N*m |

- **recorded**: the real store of the 04C recording run
  (`results/experience_memory/recording_run/experiences.sql`, database
  schema 2, migrated to schema 5 on opening). No trial has a confirmed
  outcome, and those experiences declare no object attributes beyond the
  category (version 1 did not record them): every retrieved trial has
  coverage 0.05, similarity 0 and evidence class `none`, and the other
  gripper's trials are rejected at the compatibility stage. Memory falls
  back to the frozen adaptive baseline, unchanged. This is the realistic
  result: without an approved outcome-confirmation source, memory never
  activates.
- **SYNTHETIC confirmed**: three labelled synthetic variants of that
  gripper's recorded adaptive trials (declared context set to the task's,
  initial effort 10 % above the baseline, all other parameters the
  baseline's), each with a SYNTHETIC operator confirmation of success,
  accepted only by the demo's explicit confirmation policy. The gates
  pass, the medoid selects one of the observed tuples and the constraint
  check accepts it (within ±20 % of the baseline effort). This shows the
  decision logic activating. **It is not evidence that the parameters
  work or that memory improves grasping.**

Files: `summary.json` (the table), `decisions.jsonl` (each decision's full
audit record as the store recorded it: query, retrieved and rejected
experiences with similarity, coverage, evidence and compatibility,
eligibility, medoid candidates, negative evidence, constraint checks,
final parameters, reasons and configuration identity). The decisions are
deterministic: the decision time is one day after the latest trial of
each history.

Reproduce:

    python scripts/demo_memory_aware_grasping.py --output <dir>

Regenerated in 05B, after memory selection 1.0.0 was provisionally frozen
(C13). Only three fields changed:
- the configuration's version (0.5.0 to 1.0.0);
- its status (`provisional` to `provisionally_frozen`);
- its SHA-256.

The decision references, which are content hashes, changed with them.
Every recommendation, fallback and parameter is identical.

# Adaptive grasping benchmark: validation split (04B C22)

Both policies on all 192 validation scenarios of scenario set v2 (96 per
gripper), run once, after the adaptive configuration was frozen (1.0.0)
and after the development comparison. Nothing was tuned or changed on
these results. The reserved evaluation split was not run.

- `conventional/`: the frozen conventional profiles 0.3.0 as the separately
  versioned concurrent-load comparator
  (`conventional-concurrent-load-comparator/1`); the historical 03D
  baseline results are unchanged.
- `adaptive/`: the frozen adaptive controller.
- `comparison.json`: `benchmarks/adaptive_grasping/compare_policies.py`
  (the `untuned_repetitions` entry is meaningless here: no validation
  trial was used in tuning).

Each directory: `application.jsonl.gz` (application records),
`evaluation_v2.jsonl` (evaluator only), `load.jsonl`, `run.json`
(configuration hashes, relaunches, release problems).

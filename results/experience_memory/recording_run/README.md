# Experience recording run (04C C40)

The adaptive grasping benchmark run with `--experience-db` (recording is
off by default), both policies, on the demo's development scenarios: the
objects `cyl_s040_h060_m0250_f050` and `box_s030_h050_m0300_f050`, loads
`down_10n` and `lateral_2n5`, repetition 0, both grippers (8 trials per
policy, 16 in all). Development scenarios only.

- `conventional/`, `adaptive/`: the benchmark outputs as in
  `results/adaptive_grasping` (application records, evaluator files,
  `run.json` with the recording statuses: 8 inserted each).
- `experiences.sql`: the full SQL dump of the SQLite experience store both
  runs recorded into (database schema 2, `grasp-experience/1`; `*.db`
  files are not committed). Restore with
  `sqlite3 experiences.db < experiences.sql`. It was written from the
  application records only; the evaluator files beside it were never read
  by the recorder.
- `summary.json`: `benchmarks/experience_memory/inspect_store.py`: counts,
  a scan of the database's full SQL dump for evaluator and scenario words
  (none found) and one explained retrieval per gripper.

Reproduce (each run in a ROS domain of its own):

    python benchmarks/adaptive_grasping/benchmark.py --policy conventional \
        --split development --object cyl_s040_h060_m0250_f050 \
        --object box_s030_h050_m0300_f050 --load down_10n --load lateral_2n5 \
        --repetitions 1 --output <dir>/conventional --experience-db <dir>/experiences.db
    (the same with --policy adaptive and --output <dir>/adaptive)
    python benchmarks/experience_memory/inspect_store.py \
        --db <dir>/experiences.db --output <dir>/summary.json

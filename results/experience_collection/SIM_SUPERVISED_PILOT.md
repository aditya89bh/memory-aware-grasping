# Simulation-supervised collection pilot (05E C07)

Development-only pilot of the simulation-supervised collection
(`config/experience_collection_sim_supervised.yaml` 1.0.0, ADR 0006):
the first 10 planned trials of each gripper (2 development scenarios x
5 initial efforts), through the full ROS 2 and MuJoCo path, both
grippers in parallel on separate ROS domains (as the full run).
Labelled offline with `collect.py label`, checked with
`supervised_report.py`. **These trials are not part of the final
history**: the full collection (C08) runs into its own directory and
database, and runs every planned trial itself.

## Attempt 1: `sim_supervised_pilot/` (preserved)

Software: tree modified (the runner and report were not yet committed).
20/20 trials recorded, evaluated and labelled; 0 rejections; every
report check passed.

The resume exercise that followed (on a scratch copy of the Franka
directory, not kept: extend by 2 trials, interrupt a run during a trial,
resume) showed that resume works: recorded trials were skipped, the
interrupted trial (started, no record) ran again and was listed as a
replacement. It also showed a **defect**: labelling a directory a second
time rejected every earlier label ("labels are never replaced"), because
the new label's generation time gave it another id. Fixed in b0c6212
(an earlier label of the same joined pair is kept; a different one is a
conflict), with tests. Attempt 1's labels were made by the pre-fix code;
first-time labelling did not change.

## Attempt 2: `sim_supervised_pilot_2/` (the pilot of record)

Software b0c6212, tree unmodified. Elapsed 65 s for 20 trials.

| | Franka Hand | Robotiq 2F-85 |
|---|---|---|
| planned (full collection) | 300 | 300 |
| attempted / recorded / evaluated / experiences | 10 / 10 / 10 / 10 | 10 / 10 / 10 / 10 |
| labelled / invalid / rejected | 10 / 0 / 0 | 10 / 0 / 0 |
| application outcomes | unknown 10 | unknown 10 |
| supervisory outcomes (criterion v2) | success 10 (retained) | success 10 (retained) |
| efforts | 16, 18, 20, 22, 24 N: 2 each | 2.0, 2.25, 2.5, 2.75, 3.0 N*m: 2 each |
| report checks | all pass | all pass |

Labelling again: 10/10 `already_stored`, same label ids, both grippers.
Report: `sim_supervised_pilot_2/report.json`.

What the pilot verified: records, evaluations and experiences are
one-to-one; every trial was matched on its unique trial id and its
stored experience (record hash); labels verify; SQLite integrity; no
evaluator key in any stored experience or label; the application's
outcome stays `unknown`; labelling is idempotent; resume and replacement
logging work.

What it did **not** exercise: an invalid evaluation, a failure label and
a rejected pair. All 20 trials were retained; these paths are covered
only by unit tests (`test_offline_labelling`, `test_supervisory_labels`).
The pilot's 20 successes say nothing about the full collection's balance.

Runtime estimate: about 3.3 s per trial per gripper with both grippers
in parallel; the full 600 trials (300 per gripper, in parallel) about
35-45 minutes including launches.

## Files

Per gripper: `application.jsonl`, `evaluation_v2.jsonl`, `load.jsonl`,
`attempts.jsonl`, `labelling.jsonl` (audit), `run.json` and `runs.jsonl`,
`launch.log.gz`, and the database as `experience.sqlite.gz` (`*.sqlite` is
not versioned; `gunzip -k` restores the identical file). SHA-256 of the
databases:

- `sim_supervised_pilot/franka_hand/experience.sqlite`: `2218f6b51ee1d17457d351bfac11ff7888b91a89c0050a1f848445af9bacf640`
- `sim_supervised_pilot/robotiq_2f85/experience.sqlite`: `ea8446fc9df380fbbf91e3986f785413c41d106c4a4076e68fefee2e1975a66f`
- `sim_supervised_pilot_2/franka_hand/experience.sqlite`: `daf361571b708a5b3a4320c1b8df17b6fbee93f18572ee711c94086caeb26de1`
- `sim_supervised_pilot_2/robotiq_2f85/experience.sqlite`: `6cdafbe90dbb1358742ee979887b480802434758136c113d1638c4884402593c`

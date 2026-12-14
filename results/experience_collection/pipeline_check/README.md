# Pipeline check: bounded development collection (05B C21)

**A pipeline check, not evidence.** These histories exist only to show
that collection, ingestion and freezing work end to end through the full
ROS 2 and MuJoCo loop. They are not the declared history (600 trials,
not approved) and must not be used as one.

Per gripper, four trials:
- the first four of the declared collection order;
- one object (`box_s030_h050_m0080_f100`), load `down_5n`;
- the four grid efforts the shuffled order puts first;
- the bench lasers on (experimental).

Commands, at commit `9d865be` with a clean tree:

    collect.py run --gripper <g> --limit 4 --bench-sensing \
        --output results/experience_collection/pipeline_check
    collect.py ingest --database <g>/experience.sqlite \
        --confirmations <g>/confirmations_bench.jsonl
    collect.py freeze --database <g>/experience.sqlite

| gripper | trials | bench verdicts | confirmations offered | accepted | frozen SHA-256 |
|---|---|---|---|---|---|
| franka_hand | 4 (24, 20, 18, 22 N) | 4 success | 4 | 0 | `3cfa7f77...` |
| robotiq_2f85 | 4 (2.75, 3.0, 2.5, 2.25 N*m) | 4 success | 4 | 0 | `49bc1dce...` |

**Ingestion.** Ingestion ran under the default confirmation policy, which
authorises no source. All four bench candidates per gripper were refused as
`unauthorised` (`ingestion.jsonl`). This is the intended behaviour: the
bench laser source is experimental and not approved.

**The frozen histories.** Each holds 4 experiences, all `unknown`, with 0
confirmations. The databases are read-only, and the manifests are
`experience.sqlite.frozen.json`.

`launch.log` is gzipped.

# Retention through ROS 2: development and validation splits

Scenario set `v1` (`ros2_ws/src/grasping_simulation/config/experimental_scenarios_v1.yaml`):
the development (17 objects) and validation (9 objects) splits, both
grippers, three placements and four loads, 624 trials. The reserved
evaluation split was not run. The frozen conventional profile file was used
(`profiles_sha256` in `run.json`). See `benchmarks/ros_retention/README.md`.

| File | Written by | Content |
|---|---|---|
| `application.jsonl.gz` | `measure.py`, application node | the application's own trial records (gzip; 8.4 MB uncompressed, over the repository's 1 MB file limit) |
| `evaluation.jsonl` | `measure.py`, evaluator node | evaluator records, `source: evaluator:ros2` |
| `run.json` | `measure.py` | scenario set, profile hash, trial count, release problems (none), topics each application node subscribed to |
| `headless.jsonl` | `headless.py` | evaluator records of the same scenarios, headless |
| `comparison.json` | `agreement.py` | label agreement per gripper and load, disagreements, displacement differences |

Application and evaluator records share only the trial id. They are joined
offline, for reporting only.

## Provenance

- Environment: ROS 2 Jazzy, MuJoCo 3.12.0, mujoco_ros2_control 0.1.4,
  Python 3.12, in a 4-CPU container. For part of the run, launch tests with
  2 to 4 additional busy processes ran on the same host (different ROS
  domain).
- `measure.py` ran from 04:43 to 05:39 UTC on 2026-12-09, with
  `benchmarks/ros_retention/measure.py` as committed in `44861b8`. The
  application node's code (`grasping_control`) was imported once at the
  start, at `1b0944c`.
- The workspace install is symlinked to the sources, and the gateway is
  started again for every gripper and object. During the run, the gateway
  source was changed (commit `f73d90d`: execution deadline counted from the
  request, confirmation waits). Groups launched before about 04:50 used the
  gateway of `1b0944c`; later groups used that of `f73d90d`. The change only
  affects goals whose deadline expires or whose cancellation is awaited. No
  application record in this run contains a timeout, cancellation,
  preemption or execution failure.
- `headless.py` ran at `a0e99f4`. It is deterministic.
- `agreement.py` ran at `a0e99f4`.

Reproduce:

    ROS_DOMAIN_ID=77 python benchmarks/ros_retention/measure.py \
        --split development --split validation --output <dir>
    python benchmarks/ros_retention/headless.py \
        --split development --split validation --output <dir>
    python benchmarks/ros_retention/agreement.py <dir>

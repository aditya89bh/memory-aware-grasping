# Frozen inputs of E2 (06A)

`experiment_manifest.json` (`experiment-manifest/1`, content SHA-256
`cf5e11f47651fc433bf63b78c1b259dcb2e7fd378e462748a486f5abbec0bcc1`) is the
versioned manifest for **condition E2 only** (`"conditions": ["E2"]`).
`benchmarks/memory_aware_experiment/manifest.py create --task-inputs
benchmarks/experience_collection/task_inputs_v2.yaml --condition E2` created
it from a clean tree at `a9cc87dba9ed0a2b1e6d01e2e54a75725a001a5e`.

`experiment.py run` refuses to use this manifest for any other condition,
and refuses task inputs whose SHA-256 differs from its `task_inputs` entry.
The E1 manifest (`../frozen/experiment_manifest.json`, content SHA-256
`e1fba6ee…5619`) is unchanged and is still the one E1 ran under.

## Differences from the E1 manifest

| Entry | E1 manifest (`e48020d`) | E2 manifest (`a9cc87d`) | Why |
|---|---|---|---|
| `conditions` | absent (any condition) | `[E2]` | The manifest is versioned per condition (06A scope item 6) |
| `task_inputs` | `task_inputs_v1.yaml`, `8629d5a8…f598d` | `task_inputs_v2.yaml`, `20388373…f2f5` | v2 adds the eight validation objects (06A scope items 2–3) |
| `benchmarks/experience_collection` tree | `a876d734…` | `0d3dc16d…` | `task_inputs.py` gained `--version 2` and provenance; `task_inputs_v2.yaml` added |
| `benchmarks/memory_aware_experiment` tree | `8535fca4…` | `fe927773…` | `manifest.py`/`experiment.py` name the task inputs and the condition; `comparative.py` added (offline analysis) |
| `ros2_ws/src/grasping_control` tree | `b08efa53…` | `a5bd61a5…` | Tests only: `test/test_task_inputs_v2.py`, `test/offline_tools.py`, `test/test_experiment_manifest.py`, and one test registration in `CMakeLists.txt` |

Every other entry is identical: both history databases
(`bd0bae43…cf5`, `96e0fff4…b30`), their label-id hashes, the raw collection
records, the collection and labelling configuration, the memory selection
configuration (`cd1e70bd…`), the eligibility policy (`923bc4ae…`), the
adaptive configuration (`fb8678f0…`), the scenarios (`da5ca32f…`), the
`benchmarks/adaptive_grasping` and `ros2_ws/src/grasping_simulation` trees,
and the labelling and collection code.

## Invariance checks (06A scope item 7)

Run before creating this manifest, all passing:

* `git diff 9c59d8e -- ros2_ws/src/grasping_control/grasping_control
  ros2_ws/src/grasping_control/config ros2_ws/src/grasping_simulation` is
  empty: no controller, selection rule, configuration, scenario or
  criterion code changed in 06A.
* The SHA-256 of each gunzipped history equals the frozen value.
* `task_inputs_v1.yaml` regenerates byte-identical and is unchanged; every
  development object and load in v2 equals v1
  (`test_task_inputs_v2.py`).
* `manifest.py verify` on this manifest: `verified: true`, no problems.
* Task-input, manifest and supervision-leakage tests: 33 passed.

## Verify by hand

```bash
for g in franka_hand robotiq_2f85; do
  gunzip -kf results/experience_collection/sim_supervised_v1/$g/experience.sqlite.gz
  chmod 444 results/experience_collection/sim_supervised_v1/$g/experience.sqlite
done
python benchmarks/memory_aware_experiment/manifest.py verify \
  --manifest results/memory_aware_experiment/frozen_E2/experiment_manifest.json
```

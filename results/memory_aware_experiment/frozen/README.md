# Frozen inputs of E1 and E2 (05F C14)

`experiment_manifest.json` (`experiment-manifest/1`, content SHA-256
`e1fba6ee4d6271cf135001ab4d13f3311dfb6971a60a153f2983f3d252ef5619`) is the immutable record of everything the
comparative experiment reads. It was created by
`benchmarks/memory_aware_experiment/manifest.py create` from a clean tree at
`e48020d2ef9291605fbd3efd197d4ed2dca3f766`. The file is written read-only, it is
never replaced (`create` refuses an existing manifest), and it carries the
hash of its own content.

`experiment.py run` requires `--manifest` for an approved run. Before the
first trial and after the last, it verifies every hash below, the history it
is given, and the eligibility policy, and it refuses to run on any
difference. Verify by hand:

```bash
for g in franka_hand robotiq_2f85; do
  gunzip -kf results/experience_collection/sim_supervised_v1/$g/experience.sqlite.gz
  chmod 444 results/experience_collection/sim_supervised_v1/$g/experience.sqlite
done
python benchmarks/memory_aware_experiment/manifest.py verify \
  --manifest results/memory_aware_experiment/frozen/experiment_manifest.json
```

Any later change to the code trees below, to a configuration, to the
scenarios, to the task inputs, or to a raw record makes verification fail.
E1 and E2 must then either run from the frozen revision, or wait for a new
manifest approved by the project owner.

## Histories

| Gripper | Frozen database SHA-256 | Experiences | Labels (usable) | Label ids SHA-256 |
|---|---|---:|---|---|
| franka_hand | `bd0bae439196ff0b850ea936563746dd7019dc3a28eb5a40b8aef22b132abcf5` | 295 | 295 (292) | `f2a15d157cdc8795049a72ed05fd3741f0bd46e077123e9f5eb4a0f01da10cec` |
| robotiq_2f85 | `96e0fff4f5f4439d098fcdbfa667109d58fc22d021d76fa00e382acf7cdd5b30` | 300 | 300 (294) | `99ee6626431bddd28c5a41d54acf36963776b61f841a9e3eefc7280387d74368` |

## Code

| Code tree | Git tree id at the frozen revision |
|---|---|
| `benchmarks/adaptive_grasping` | `7f861fd5d2416fa4e11405ba6079cf56374cdcb4` |
| `benchmarks/experience_collection` | `a876d73487946ace5a7691a96123cfe377394197` |
| `benchmarks/memory_aware_experiment` | `8535fca4ce4f818b7a5d0efa7794b436ef4a6ced` |
| `ros2_ws/src/grasping_control` | `b08efa53e675070c3284ee0cb8dec70d0d30a591` |
| `ros2_ws/src/grasping_simulation` | `a6e866d51098bf96f4a1662f339276c008fc30b2` |

## Files

| Role | Path | SHA-256 |
|---|---|---|
| collection_and_labelling_config | `ros2_ws/src/grasping_control/config/experience_collection_sim_supervised.yaml` | `d7ffd5c5d9862182fa564ef7b6029efdfe6d4222bc241f92b141ea5deb97c131` |
| memory_selection_config | `ros2_ws/src/grasping_control/config/memory_selection.yaml` | `cd1e70bdd7c68ad81d3e787adb2f07a56f16c5867d4cc21866ab67b5c830e3fe` |
| eligibility_policy | `ros2_ws/src/grasping_control/config/memory_eligibility_sim_supervised.yaml` | `923bc4aecbb18eacdea511887d6cdbf88ca5c062ccb136c0b710bca9330d0d70` |
| adaptive_config | `ros2_ws/src/grasping_control/config/adaptive_controllers.yaml` | `fb8678f0ab15beb6400334c7063a1e15862e1541b36378dba96caeebf8dee6f9` |
| scenarios | `ros2_ws/src/grasping_simulation/config/experimental_scenarios_v2.yaml` | `da5ca32f54264e1b6a7f32b19bbc407fdbaff16c84fb20ccc658d4bc6bb3237b` |
| task_inputs | `benchmarks/experience_collection/task_inputs_v1.yaml` | `8629d5a831b2d61c3b29aad244f68bd5849fe0a9dd7424b0fcca0cede7f9598d` |
| labelling_code | `benchmarks/experience_collection/labelling.py` | `a3c2ecd74a8d925e417d00c285e4770dc9d22c500f9243a6ee9edfac39dca4df` |
| collection_code | `benchmarks/experience_collection/collect.py` | `730740f01951cb3cee00d50066d6fbf7de35103990c2269dc16b9394390fab5a` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/application.jsonl.gz` | `2c19122c0482120bd5c1131b6000ca8f73d6a9617751a887790960d8871b7613` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/evaluation_v2.jsonl` | `03019246aa155a6fbe9c7c27f9015a478a0a06571837feb8335828be6c19315c` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/load.jsonl` | `5317d71f584694d5eb9027a0c039ba024a5813799c880c67fe2630ab61604317` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/attempts.jsonl` | `2f0139bb19bda8b7235dd64599cdb89e1d4362d1391fb8b70f4c802ea2980c2f` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/labelling.jsonl` | `0f5b6089b0125eac5d8fa481f753e535a5a4757d0339fb8a8225c931286bf50a` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/run.json` | `d03d4adbcb219602232bb240a1ee6546ed7892a14b2ac2d7049a7e5a0a4c634a` |
| raw:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/runs.jsonl` | `00ac82a947d57e5859caa6bd7570292adb872b3b8227fdec357c8e4eacb99fa1` |
| history:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite.gz` | `b18208bded9eabbc113f39b5e8f5d83f1d817208ae069411eb96557111994b9c` |
| history:franka_hand | `results/experience_collection/sim_supervised_v1/franka_hand/experience.sqlite.frozen.json` | `6a3358a7d15bdafccf9424de3aafbbf92e8640b449c986226e9df80ac333c659` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/application.jsonl.gz` | `abf6b4dd6845224d1c79505271a76cab66bb2c188ff89654eecc228cc8d140b0` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/evaluation_v2.jsonl` | `31617098e170ca40905f4680ab21f06f764d8fbf3599172594aad68893e63726` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/load.jsonl` | `c30f923e6e11f96297f4cdaa38de1e0eef3f959b6aff730ff0cc9b8ef8319820` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/attempts.jsonl` | `c0db40ba13ab07b9b443d24a7fda8054f559a723ea1c8b5ceff35ad01ed0c871` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/labelling.jsonl` | `78f47ed29a861255172072be908f179542beda1c8f20d6b3e89f15f9ead47ea6` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/run.json` | `fd888472bc30f5651168165b7c39bf766842ef46eb63f96365f5256e355c2fad` |
| raw:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/runs.jsonl` | `97368a70799fe1c23161ef249f79cfe0480d4cc23c49f09d6ce2f3bd0dfca4e0` |
| history:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite.gz` | `098f82032e629c0839bc60cbabf653437b2727bdbac4b9116f6a7de5180cfe7e` |
| history:robotiq_2f85 | `results/experience_collection/sim_supervised_v1/robotiq_2f85/experience.sqlite.frozen.json` | `5aa00bb2bafd9932e7080b5074a0fb5ac52df70b1d17f2326e586dcdcbff3be2` |

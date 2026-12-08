# Conventional baseline tuning

Chooses the fixed speed and effort of the conventional grasp baseline
(`ros2_ws/src/grasping_control/config/conventional_profiles.yaml`) on
development objects, and reports the frozen profiles on held-out objects.
Module: `grasping_simulation.conventional_tuning`; runner: `tune.py`;
configuration: `config.yaml`.

## Split

Fixed before any run.

| Split | Objects | Declared category |
|---|---|---|
| development | `cylinder_d30`, `cylinder_d70` | small, large |
| held-out | `cylinder_d50`, `cube_40` | medium, small |

Parameters are chosen on the development objects only. The held-out
objects run only the frozen profile file, never the grid
(`--split held_out` has no grid and refuses a profile file whose status is
not `frozen`). A test checks that the held-out results were produced with
the current profile file (its SHA-256), so they must be rerun whenever it
changes. With two objects per split, every result
is **preliminary**: it shows how the baseline behaves on these simulated
objects, not a general grasp success rate.

## Trial

Each trial is one conventional grasp, run headless with the native values
the controller would send. They are resolved from the profile file by the
application's own adapter and resolver.

1. Open to the profile's opening.
2. Close towards the profile's closing target at the speed, with the effort
   limit.
3. Keep the target commanded for the profile's observation window.
4. Test retention independently, with the evaluator's criterion
   (`evaluation.RetentionCriteria`, unchanged): remove the pedestal and
   apply a downward load of 5 N to the object for 1 s. The object is
   retained if it moves at most 5 mm.

Each object and combination runs 3 times: nominal placement, then two
placements offset in x and y by up to 2 mm (seed 2026). These repetitions
check that the labels are repeatable. Repeated runs with the same inputs are
deterministic.

| Metric | Meaning |
|---|---|
| `label` | evaluator retention label (`retained`, `not_retained`) |
| `displacement_under_load_m` | object movement during the retention test |
| `closing_duration_s` | ramp start to the last exit from the settled band (native tolerance) |
| `first_contact_s` | first gripper–object contact |
| `actuator_effort`, `effort_saturated` | actuator output before the load, in the gripper's native effort unit, and whether it is at the limit |
| `contact_force_n` | total normal force on the object before the load, N |
| `displacement_before_load_m` | object movement during the grasp |

Franka efforts are tendon forces in N; Robotiq efforts are driver torques in
N·m. They are summarized and selected per gripper and never compared.

## Selection rule

Fixed before any run (`conventional_tuning.select`):

1. the highest retention rate over the development trials;
2. then a one-step margin: the next lower effort in the grid, at the same
   speed, also reaches that rate;
3. then the lowest effort;
4. then the shortest mean closing duration;
5. then the lowest speed.

The runner prints and records the selection. It never edits the profile
file: a selected combination is copied into the profile file by a reviewed
commit.

## Run

With ROS 2 and the workspace sourced and the dev virtualenv active:

```bash
python benchmarks/conventional_baseline_tuning/tune.py --split development
```

```bash
python benchmarks/conventional_baseline_tuning/tune.py --split held_out
```

Results go to `results/conventional_baseline_tuning/<gripper>_<split>.json`.

To check that a fresh run reproduces the committed results, write it to
another directory and compare:

```bash
python benchmarks/conventional_baseline_tuning/compare.py <fresh directory>
```

`compare.py` requires the same selection, the same profile file for the
held-out results (SHA-256), and per trial the same native parameters and
evaluator label. Continuous measurements must agree within tolerances.
CI runs both splits with `--require-clean` and this comparison on every
push.
Each file records the configuration and profile file hashes, the code
revision, the environment, the retention criterion, every trial, the
per-combination summaries and (development) the selection.

## Limitations

- These are measurements of the headless replica of the trajectory backend,
  not of the ROS 2 loop or of real grippers. The ROS 2 integration tests
  check the tuned profiles end to end.
- Retention is simulator ground truth and evaluator data. It is never a
  controller input and never enters an application record.
- Two development objects; default MuJoCo friction; one load direction.

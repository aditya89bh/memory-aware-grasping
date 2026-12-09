# Retention through ROS 2

Measures whether the frozen conventional baseline retains the grasped
object, through the full ROS 2 and MuJoCo loop. Runs the experimental
scenarios (`experimental_scenarios_v1.yaml`) of the development and
validation splits. The reserved evaluation split is never run here.

Runner: `measure.py`.

## Roles

Each trial has two roles. They use separate ROS 2 nodes and separate
records.

| | Application (`retention_application`) | Evaluator (`retention_evaluator`) |
|---|---|---|
| Code | `grasping_control.application`: gripper session over the gateway, `ConventionalController` with the frozen profile file | `grasping_simulation.ros_evaluation`, `grasping_simulation.evaluation` |
| Reads | `/joint_states`, the gateway's action, readiness service and outcome topic | `/evaluator/object_odometry` |
| Acts | open, grasp, observe for 1 s; release once the evaluation is done | reset the world and place the object; remove the support; apply the load |
| Writes | `application.jsonl` (the application's own `TrialRecorder`) | `evaluation.jsonl` (`EvaluationRecord`, `source: evaluator:ros2`) |

The two record files are joined offline, by trial id only. No evaluator
measurement or label reaches the controller, the session or the
application's recorder. The controller's trial is complete and recorded
before the evaluator measures anything. The object category is declared
from the object's nominal width, as a task would declare it: small up to
40 mm, medium up to 60 mm, large up to 75 mm. It is never sensed. `run.json`
lists the topics the application node subscribed to, for the boundary
check.

## Trial

1. Evaluator: `reset_world`, with the object at the grasp point plus the
   scenario's placement offset. The support is back under the object.
   Wait 0.5 s of simulated time.
2. Application: one conventional trial, run without releasing (open,
   grasp, observation window). The grip is kept and the target stays
   commanded.
3. Evaluator: move the free support beside the gripper, then apply the
   scenario's load to the object for 1 s (`/evaluator/apply_wrench`).
   Measure the displacement from the start of the load to the end of the
   window, then label it with the retention criterion: retained if the
   object moved at most 5 mm.
4. Application: release through the session.

The harness launches `gripper_control.launch.py ... evaluator_tools:=true`
once for each gripper and object. Each launch uses the force_pid models
and the trajectory backend, which are the frozen profiles' backend.

## Running

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    ROS_DOMAIN_ID=77 python benchmarks/ros_retention/measure.py \
        --split development --split validation

Filters: `--gripper`, `--object`, `--load`, `--repetitions`. Results are
written to `results/ros_retention/<splits>/`.

## Headless comparison

`headless.py` runs the same scenarios headless
(`grasping_simulation.conventional_tuning.run_trial`). It uses the frozen
profile's native values, a static pedestal whose collisions are removed for
the retention test, and the load applied with `xfrc_applied` in the world
frame. It writes `headless.jsonl`, keyed by the same trial ids.
`agreement.py <directory>` joins `headless.jsonl` and `evaluation.jsonl`, both
evaluator records. It writes `comparison.json`: the label agreement per
gripper and load, every disagreement with the displacements on both sides, and
the difference in displacement under load for trials retained on both sides.
Application records are not read.

The two paths differ in ways the comparison is meant to show:

| | Headless | ROS 2 |
|---|---|---|
| Control | the controller's ramp, stepped in the same process | gateway and joint_trajectory_controller, at the controller manager's rate |
| Support | static pedestal; its collisions are switched off | free body moved beside the gripper |
| Load | `xfrc_applied`, world frame, for the window | ExternalWrenchPlugin, body frame (converted from the world frame at the start), for the window plus 0.2 s |
| Start | a scene built with the object at the grasp point plus the offset | `reset_world` with the object at the same place, then 0.5 s to settle |

`grasping_control/test/test_ros_retention_harness.py` runs two scenarios
with the Robotiq: one object that is retained and one that is dropped. It
checks that the records are separate and that each trial gets its label.

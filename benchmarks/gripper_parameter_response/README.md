# Gripper parameter response experiments

These experiments measure how the simulated, force-actuated grippers
(actuation `force_pid`) respond to the command parameters of the gripper
command gateway. The grid (`config.yaml`) varies the target position, the
speed limit, the effort limit and the grasp object.

| | Franka hand | Robotiq 2F-85 |
|---|---|---|
| Targets | 0.03 m (partial), 0 m (closed) | 0.2 rad (partial), 0.8 rad (closed) |
| Speeds | 0.01, 0.05, 0.1 m/s | 0.2, 1.0, 1.5 rad/s |
| Efforts | 5, 20, 60 N | 0.5, 2.5, 5 N·m |
| Objects | none, `cylinder_d50`, `cube_40` | none, `cylinder_d50`, `cube_40` |

That is 54 trials per gripper. Each trial starts open, ramps the reference
to the target at the speed with the PID output clamped to the effort, and
continues for 1.5 s after the ramp. Measured, per trial:

| Field | Meaning |
|---|---|
| `final_position`, `reached` | joint position at the end; within the goal tolerance of the target |
| `motion_time` | from the ramp start to 90 % of the travel actually made |
| `tracking_error` | largest reference − position difference before first contact |
| `first_contact_time` | first gripper–object contact (simulator ground truth), or null |
| `actuator_force` | actuator force at the end (effort unit) |
| `contact_force` | total normal force of the gripper on the object at the end, N |
| `object_displacement` | object displacement from its start to the end, m |

The trials run headless, in the replica of the ROS 2 position loop
(`grasping_simulation.force_control`). Contacts, the object pose and the
actuator force are simulator ground truth and serve only for evaluation.
MuJoCo is deterministic, so a run reproduces the same numbers on the same
build. The ROS 2 tests in `grasping_control` check that the real loop
agrees (`docs/simulation/speed-control-design.md`,
`docs/simulation/effort-control-design.md`).

Run, with ROS 2 and the workspace sourced and the dev virtualenv active:

```bash
python benchmarks/gripper_parameter_response/run.py
```

Results go to `results/gripper_parameter_response/<gripper>.json`, with the
configuration, code revision and environment.

The benchmark tests run each gripper's full grid and check the expected
trends: `ros2_ws/src/grasping_simulation/test/test_franka_parameter_response.py`
and `test_robotiq_parameter_response.py`.

Limitations: these are measurements of the simulation, not of the real
grippers. The replica is not the `control_toolbox` PID itself.

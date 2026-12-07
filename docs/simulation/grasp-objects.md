# Shared grasp test objects

The same rigid objects are used with both simulated grippers so that contact
results can be compared across grippers. They are defined once in
`ros2_ws/src/grasping_simulation/mjcf/objects/` and placed into a gripper scene
by `grasping_simulation.scenes`.

| Object | Shape | Width across the fingers | Height | Mass |
|---|---|---|---|---|
| `cylinder_d30` | upright cylinder | 30 mm | 60 mm | 0.05 kg |
| `cylinder_d50` | upright cylinder | 50 mm | 60 mm | 0.10 kg |
| `cylinder_d70` | upright cylinder | 70 mm | 60 mm | 0.15 kg |
| `cube_40` | cube, faces aligned with the world axes | 40 mm | 40 mm | 0.08 kg |

All objects use MuJoCo's default contact parameters (sliding friction 1.0) and
have a free joint (`object_joint`) on a body named `object`. The cylinders are
symmetric about the vertical axis, so they present the same width to the
Franka hand (closing along y) and the Robotiq 2F-85 (closing along x).
`cylinder_d70` is close to the Franka hand's 80 mm maximum opening and is
included as a near-limit object.

## Placement

`grasping_simulation.scenes.write_scene(gripper, object)` writes an MJCF that
includes the gripper's unmodified ROS 2 scene and adds:

- a static pedestal (radius 8 mm, inside the fingers' closing envelope; if
  the object leaves, the Robotiq pads close on the pedestal at 0.72 rad
  instead of meeting at 0.78 rad); and
- the object, centred on the gripper axis at the height of the finger-pad
  centres (Franka 0.147 m, Robotiq 0.158 m above the floor), resting on the
  pedestal.

The grippers start open (the Franka hand's ros2_control state interfaces set
`initial_value` 0.04 m; the Robotiq starts at its MuJoCo default, open), so
the object starts free of contact.

ROS 2:

```bash
ros2 launch grasping_simulation simulation.launch.py system:=franka_hand object:=cylinder_d50
```

The composed scene is written to a new temporary directory and passed to the
simulation as `mujoco_model`; `object` and `mujoco_model` are mutually
exclusive. The object's pose is published for evaluation only, on
`/evaluator/object_odometry` (see "Evaluator ground truth" in
`docs/design-decisions/0003-simulation-architecture.md`).

## Verified (`test/test_grasp_objects.py`)

- Each object's geometry type, size and mass match the table.
- For every gripper/object pair: the object starts at the grasp point with no
  contact with the gripper, and after 4 s of simulation it still has no
  contact with the gripper, has moved less than 1 mm and has tilted less than
  0.1°. Flat-on-flat pedestal contact leaves an angular-velocity jitter of up
  to about 0.03 rad/s that does not move the object.
- The Franka hand's ROS 2 description sets both fingers' initial position to
  0.04 m.

Launching `franka_hand` and `robotiq_2f85` with `object:=cylinder_d50` was
checked manually: the composed scene loaded, the controllers became active and
`/joint_states` reported the Franka fingers at 0.04 m.

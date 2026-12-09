# Gripper sensing audit

What the simulated grippers measure today, where each signal comes from and
who may read it. Audited on the simulation models and the live ROS 2 graph
of `gripper_control.launch.py` (MuJoCo 3.12.0, mujoco_ros2_control 0.1.4,
ROS 2 Jazzy), for the Franka hand and the Robotiq 2F-85 with both actuations
(`force_pid`, `servo`).

This is an inventory, not a design. The sensing proposals are in
[gripper-sensing-feasibility.md](../architecture/gripper-sensing-feasibility.md).
No signal was added or exposed for this audit.

## MuJoCo models

| Model element | Franka hand | Robotiq 2F-85 |
| --- | --- | --- |
| MJCF `<sensor>` elements | none | none |
| Actuated joint | `finger_joint1` (slide, 0–0.04 m); `finger_joint2` coupled by an equality constraint | `left_driver_joint` (hinge, 0–0.8 rad); right driver, couplers, spring links and followers coupled through the linkage and a tendon |
| Unobserved joints | `finger_joint2` (equal to `finger_joint1` up to constraint softness) | right driver, both couplers, both spring links, both followers |
| Actuator (`force_pid`) | `general` on tendon `split`, ctrl = force, force range ±100 N; the PID output clamp is the effort limit | `general` on tendon `split`, ctrl = torque, force range ±5 N·m |
| Actuator (`servo`) | `position`, kp 100, kv 10, force range ±100 N | `position`, kp 100, kv 10, force range ±5 N·m |
| Contact geometry | five fingertip pad collision boxes per finger | two pad boxes per finger (`*_pad1`, `*_pad2`, friction 0.7 and 0.6) |
| Object | free joint `object_joint`, body `object` | same |
| Support | static `pedestal` geom | same |

MuJoCo computes every quantity of the simulated world (joint positions and
velocities, actuator forces, contact points, normals and forces, object
pose and twist). None of it is a sensor in the model. What reaches ROS 2 is
decided by mujoco_ros2_control and the launch configuration, below.

## ROS 2 interfaces

### Application-visible (policy) signals

These are the topics and interfaces in
`grasping_simulation.observations.POLICY_TOPICS` and `POLICY_INTERFACES`.

| Signal | Source | Unit | Kind | Franka | Robotiq |
| --- | --- | --- | --- | --- | --- |
| Actuated joint position | `/joint_states`, `/dynamic_joint_states` (joint_state_broadcaster, `position` interface only) | m per finger / rad of the driver | simulator joint position, exact (no noise, no quantisation, no delay beyond the 100 Hz controller cycle) | `finger_joint1`, `finger_joint2` | `left_driver_joint` |
| Joint velocity | `/joint_states` `velocity` | — | **not published** (NaN). A `velocity` state interface is exported only because parallel_gripper_controller needs it; the broadcaster is limited to `position` | NaN | NaN |
| Joint effort | `/joint_states` `effort` | — | **not published** (NaN) | NaN | NaN |
| Gateway result | `/gripper/command` result: `state.position`, `reached_goal`, `stalled` | native joint unit | derived from measured position and the command target (tolerances in `config/grippers.yaml`) | yes | yes |
| Gateway outcome | `/gripper/command_outcomes` | — | how the goal ended, with the speed and effort *limits applied* (commanded, not measured) | yes | yes |
| Readiness | `/gripper/ready` | — | controller state and joint-state freshness | yes | yes |
| Simulation time | `/clock` | s | simulator time | yes | yes |
| Kinematics | `/tf`, `/tf_static`, `/robot_description` | m, rad | link transforms from the measured joint positions | yes | yes |

The application layer (`grasping_control.application`) derives aperture
from the joint position (Franka: twice the finger position; Robotiq: the
calibrated driver-to-aperture table, an estimate) and the gateway's
`stalled` flag. It has no force, contact or object signal; that is why the
outcome classifier cannot reach `SUCCESS` (see
[conventional-controller-results.md](../architecture/conventional-controller-results.md)).

### Evaluator-only signals

| Signal | Source | Unit | Kind |
| --- | --- | --- | --- |
| Object pose and twist | `/evaluator/object_odometry` (`nav_msgs/Odometry`, hardware parameter `odom_topic`) | m, quaternion, m/s, rad/s | privileged ground truth |
| Actuator position, velocity, force share | `/evaluator/mujoco_actuators_states` (`sensor_msgs/JointState`, remapped from `/mujoco_actuators_states`) | joint units; force in N or N·m times the joint's tendon share (0.5) | privileged ground truth |
| Contacts, slip, object displacement, retention | headless evaluation (`grasping_simulation.contacts`, `.evaluation`, `.conventional_tuning`) reading `mjData` directly | m, N | privileged ground truth |

`test/test_observation_boundary.py` (`GROUND_TRUTH_MODULES`) and
`test_evaluator_isolation_ros.py` check that no application code reads
these.

### Other signals on the graph (classified in assignment 03D)

Present on the live graph but listed in neither table above. Classified
field by field on a running `force_pid` simulation (Franka hand; the
Robotiq has the same structure with `left_driver_joint`) into **commanded
reference**, **controller estimate or derived value**, **measurement**
(the simulator's exact joint state as exported through ros2_control state
interfaces) and **privileged simulator data**. None of these topics is
declared policy-visible, the domain bridge does not forward them, and the
retention harness records that the application subscribes to none of them
(`run.json`, `application_subscriptions`).

| Topic | Field | Class | Note |
| --- | --- | --- | --- |
| `/gripper_controller/controller_state` | `reference.positions`, `velocities`, `accelerations` | commanded reference | joint_trajectory_controller's current trajectory point |
| | `feedback.positions` | measurement | the same joint position as `/joint_states` |
| | `feedback.velocities` | measurement, **not policy-visible elsewhere** | the joint's exact simulator velocity from the `velocity` state interface; `/joint_states` publishes no velocity |
| | `error.positions` | derived | reference minus feedback: through the known PID gains and clamp a proxy for the commanded squeeze, not a measured force |
| | `output` | commanded reference | the value written to the position command interface |
| `/controller_manager/introspection_data/{names,values,full}` | `state_interface.<joint>/position` | measurement | includes `finger_joint2/position` (Franka) |
| | `state_interface.<joint>/velocity` | measurement, **not policy-visible elsewhere** | as `feedback.velocities` |
| | `command_interface.<joint>/position` | commanded reference | the reference the hardware's position PID tracks |
| | `command_interface.<joint>/position.is_limited` | controller internal | joint-limit enforcement flag |
| | `<controller>.total_triggers`, `failed_triggers`, `topic_stats.*` | controller internal | update counts and publisher statistics |
| `/controller_manager/statistics/*` | | controller internal | controller-manager timing (pal_statistics) |
| `/controller_manager/activity` | | controller internal | controller lifecycle states |
| `/diagnostics` | | controller internal | timing and status only |
| `/mujoco_ros2_control_node/wrench_markers` (`MarkerArray`) | | **privileged simulator data** | published by `ExternalWrenchPlugin` (`evaluator_tools:=true` only): RViz arrows of the external loads being applied, i.e. evaluator information. Remapped to `/evaluator/wrench_markers` in assignment 03D |

No pressure, force or contact quantity appears in any of them. The
privileged items are the joint velocity (exact, unlike any declared
signal) and the load markers.

Recommendation (a decision, not made here): declare these as
controller-internal and keep application code from subscribing to them,
in the same way as evaluator topics, until a sensing architecture says
otherwise.

## Simulator capabilities that could provide sensing

What mujoco_ros2_control 0.1.4 and its plugins offer, checked against the
installed binaries and interface definitions. None of it is visible to the
application; the two evaluator tools are enabled for evaluation only
(docs/simulation/evaluator-separation.md, "Evaluator tools").

| Capability | How | Notes |
| --- | --- | --- |
| Force/torque sensor | MJCF `<force>` and `<torque>` sensors on a site, declared as a ros2_control `<sensor>` mapped to the MJCF sensors; published by `force_torque_sensor_broadcaster` | a wrist F/T sensor equivalent; the gripper is fixed to the world in these scenes, so the site would be at the hand base |
| IMU, frame position and orientation, magnetometer | MJCF `accelerometer`/`gyro`, `framepos`, `framequat`, `magnetometer` sensors mapped the same way | not relevant to a fixed gripper |
| Sensor noise | per sensor component, `gaussian` or `uniform` with a standard deviation | applies to mapped sensors; joint state interfaces have no noise option |
| Joint effort state | not verified as available: the hardware interface library contains the message "Joint state effort is not supported; leave 'effort' empty." | the actuator force is available only on the simulator's own actuator-state topic (evaluator); confirm before relying on an `effort` state interface |
| Free-body state | `FreeJointStatePublisherPlugin`: free-body poses and twists (`FreeJointStateArray`); setting them is a built-in service of the simulator node, `~/set_free_joint_state` (`SetFreeJointState`), present in every launch | privileged; the launch now remaps the service to `/evaluator/set_free_joint_state` (evaluator tool: support removal) |
| External wrench | `ExternalWrenchPlugin`: `apply_wrench` (`ApplyExternalWrench`) applies a wrench to a named body for a duration | evaluator tool for controlled external loads; loaded only with `evaluator_tools:=true` and remapped to `/evaluator/apply_wrench`. The force is rotated by the body's orientation (body frame), although the message comment says world frame |
| Touch (contact normal force in a site volume), actuator force sensors | MJCF `touch`, `actuatorfrc` | exist in MuJoCo but are not among the sensor types mujoco_ros2_control 0.1.4 maps; exposing them would need a plugin (`MuJoCoROS2ControlPluginBase`) or another node |

## Findings

1. **Only position is measured.** Both grippers expose one actuated joint
   position, exactly, with no noise or quantisation. Velocity and effort
   are NaN on `/joint_states`.
2. **No model has a sensor.** Every force and contact quantity is
   simulator ground truth and is kept behind the evaluator boundary.
3. **The commanded effort is known, the applied force is not.** The
   gateway reports the effort *limit* it applied; the actual actuator
   force is evaluator data.
4. **Stall is the only object-related cue** available to the
   application, derived from motion (no motion before the target).
5. **Controller-internal topics.** The controller's `controller_state` and
   the controller manager's introspection topics are neither policy nor
   evaluator topics; classified field by field above (03D). They carry the
   commanded reference and the exact joint velocity, which no declared
   policy signal provides.
6. **The simulator can model more sensing** (F/T with noise) through
   configuration alone; touch and actuator-force sensing need a plugin.

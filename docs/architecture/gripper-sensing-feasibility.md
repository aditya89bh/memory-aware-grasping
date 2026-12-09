# Gripper sensing: technical feasibility

Status: **proposal for review**. Nothing described here is implemented or
exposed to application controllers. Exposing any new signal needs the
approval of the sensing architecture first.

The current state is in
[sensing-audit.md](../simulation/sensing-audit.md): only the actuated joint
position is measured, exactly; every force, contact and object quantity is
simulator ground truth behind the evaluator boundary.

## Principles

1. **A simulated sensor stands for a physical one.** Each proposal names
   the hardware it emulates. A quantity with no physical sensor behind it
   is privileged ground truth and stays with the evaluator.
2. **Three kinds of signal**, and each must be labelled as one of them:
   - *measured*: what a physical sensor would report (emulated with its
     units, range, resolution, noise and delay);
   - *estimated*: computed from measured signals and commands by a stated
     algorithm (for example a stall or object-detection estimate);
   - *privileged*: simulator ground truth (contacts, object pose, true
     actuator force). Evaluator only.
3. **No fabricated values.** Noise, resolution and delay parameters come
   from a datasheet or a calibration of the specific hardware. Where none
   is available, the proposal says so; no figure is invented here.
   Vendor facts below are from the vendors' public documentation and are
   marked *to verify* against the exact hardware and driver versions.
4. **Same interface for simulation and hardware.** A signal is exposed
   through the interface the real driver would use, so the same
   application code would run on hardware.

## Proposals

Applicability: **native** means the stock gripper or its standard driver
provides the signal; **add-on** means extra hardware; **none** means not
available on that gripper.

### 1. Finger or driver position (exists)

| Aspect | |
| --- | --- |
| Hardware | Franka hand: finger width from the hand's motor encoders (libfranka `GripperState.width`, m; *to verify*). Robotiq 2F-85: position echo `gPO`, 0–255 over the stroke (*to verify*) |
| MuJoCo | joint `qpos` of the actuated joint (exists) |
| ROS 2 | ros2_control `position` state interface → joint_state_broadcaster → `/joint_states` (exists) |
| Unit | Franka m per finger (width = 2×); Robotiq rad of the driver, aperture by the calibrated table (estimate) |
| Noise and limitations | today exact. Emulating hardware needs quantisation (Robotiq: 256 counts over 85 mm, about 0.33 mm per count by arithmetic; Franka resolution not documented here), an update rate and a delay. mujoco_ros2_control has no noise option for joint state interfaces, so this needs a hardware-emulation step (a plugin or a node between the simulator and the application) |
| Kind | measured |
| Franka / Robotiq | native / native |

### 2. Finger velocity

| Aspect | |
| --- | --- |
| Hardware | neither gripper reports velocity (*to verify*); it must be differentiated from position |
| MuJoCo | joint `qvel` (privileged) — not to be exposed as such |
| ROS 2 | computed by an application-side or driver-side estimator from `/joint_states` positions |
| Unit | m/s or rad/s |
| Noise and limitations | differentiation amplifies position noise and quantisation; with Robotiq quantisation a single count per 10 ms cycle is about 33 mm/s, so filtering and its delay dominate |
| Kind | estimated |
| Franka / Robotiq | estimated from native position / estimated from native position |

### 3. Actuator effort or motor current

| Aspect | |
| --- | --- |
| Hardware | Robotiq 2F-85: motor current `gCU` (*to verify* scale and resolution). Franka hand: no force or current measurement in `GripperState` (*to verify*); grasp force is commanded open loop |
| MuJoCo | actuator force (`actuator_force`, or an MJCF `actuatorfrc` sensor) |
| ROS 2 | an `effort` state interface (not verified as available in mujoco_ros2_control 0.1.4; see the audit) or a plugin publishing a `JointState` effort; on hardware the Robotiq driver's status topic |
| Unit | simulation N (Franka tendon) or N·m (Robotiq driver); hardware current in A. The mapping torque → current needs a motor and transmission model with friction, which is not available |
| Noise and limitations | the simulated force is exact and includes no friction or back-drive losses; hardware current includes friction, gear losses and ripple. Without a calibrated current model the simulated value would be a privileged force mislabelled as current |
| Kind | measured on the Robotiq (as current) once a current model exists; until then privileged |
| Franka / Robotiq | none / native |

### 4. Grasp or object-detection status

| Aspect | |
| --- | --- |
| Hardware | Robotiq 2F-85: object-detection status `gOBJ` (in motion; stopped by contact while opening; stopped by contact while closing; at the requested position; *to verify*). Franka hand: `GripperState.is_grasped`, from a grasp command's width window `epsilon_inner`/`epsilon_outer` (*to verify*) |
| MuJoCo | none needed: derived from position, its rate and the command |
| ROS 2 | the gateway's `stalled` and `reached_goal` result flags already provide this kind of estimate; a Robotiq-like status or a Franka-like width window would be computed in the same place |
| Unit | enumeration / boolean |
| Noise and limitations | a stall is not an object: a jam, a mechanical stop or a very soft object are confused with it. The Franka window needs the expected object width, which the application does not know |
| Kind | estimated |
| Franka / Robotiq | estimated as on the hardware / estimated as on the hardware |

### 5. Wrist force/torque

| Aspect | |
| --- | --- |
| Hardware | a six-axis F/T sensor between the arm flange and the gripper (add-on; for example an ATI or Robotiq FT 300 sensor) |
| MuJoCo | MJCF `<force>` and `<torque>` sensors on a site at the gripper mount (the gripper is fixed to the world in these scenes) |
| ROS 2 | ros2_control `<sensor>` mapped to those MJCF sensors by mujoco_ros2_control, published by `force_torque_sensor_broadcaster` as `geometry_msgs/WrenchStamped`; noise per component, `gaussian` or `uniform` |
| Unit | N, N·m |
| Noise and limitations | needs the sensor's noise, bias, drift and bandwidth from its datasheet; gravity of the gripper must be compensated (a `FtsGravCompPlugin` exists); measures the object's weight and external loads, so it can show a drop or slip after lifting, but not which finger touches |
| Kind | measured |
| Franka / Robotiq | add-on / add-on |

### 6. Fingertip contact or tactile force

| Aspect | |
| --- | --- |
| Hardware | tactile pads or force-sensitive resistors on the fingertips (add-on; neither gripper has them stock) |
| MuJoCo | MJCF `touch` sensor on a site covering a pad (sum of contact normal forces in the site volume), or `<force>` sensors on pad sites |
| ROS 2 | `touch` is not mapped by mujoco_ros2_control 0.1.4: needs a plugin (`MuJoCoROS2ControlPluginBase`) publishing per-pad values |
| Unit | N per pad (or a dimensionless reading for an FSR, after its calibration curve) |
| Noise and limitations | MuJoCo contact forces depend on the soft-contact parameters (`solref`, `solimp`) and the pad geometry; FSRs are nonlinear with hysteresis and drift. Without a calibrated pad model the reading is close to ground truth |
| Kind | measured, if a calibrated pad model exists; otherwise privileged |
| Franka / Robotiq | add-on / add-on |

### 7. Commanded squeeze (reference error)

| Aspect | |
| --- | --- |
| Hardware | none: on hardware this is controller-internal |
| MuJoCo | not a sensor |
| ROS 2 | `/gripper_controller/controller_state` (reference − feedback) with the known PID gains and the effort limit |
| Unit | N or N·m (computed) |
| Noise and limitations | a command, not a measurement: it says how hard the controller *tries* to squeeze, not what force acts. Specific to the `force_pid` simulation backend |
| Kind | estimated (from commands); simulation-specific |
| Franka / Robotiq | none on hardware / none on hardware |

### 8. Object pose, contacts, slip (privileged)

| Aspect | |
| --- | --- |
| Hardware | none on the grippers (vision or markers would be a separate system) |
| MuJoCo | free-joint state, `mjData.contact` |
| ROS 2 | `/evaluator/object_odometry`; headless evaluation reads `mjData` |
| Unit | m, rad, N |
| Noise and limitations | exact |
| Kind | privileged: evaluator only, never application input |
| Franka / Robotiq | — |

## Summary

| # | Signal | Kind | Franka | Robotiq | Effort to add |
| --- | --- | --- | --- | --- | --- |
| 1 | position | measured | native | native | exists; emulation of resolution and delay needs a plugin or node |
| 2 | velocity | estimated | from position | from position | application-side filter |
| 3 | effort / current | measured (Robotiq) | none | native | plugin + a calibrated current model |
| 4 | object-detection status | estimated | as hardware | as hardware | gateway-side; partly exists (`stalled`) |
| 5 | wrist F/T | measured | add-on | add-on | configuration (MJCF sensors, ros2_control sensor, broadcaster) |
| 6 | fingertip contact | measured with a pad model | add-on | add-on | plugin + pad model |
| 7 | commanded squeeze | estimated | none | none | none; simulation-specific |
| 8 | object pose, contacts | privileged | — | — | evaluator only |

## Decisions required

1. Which signals the adaptive and memory architectures may use, given
   that only 1, 2 and 4 exist on both stock grippers.
2. Whether add-on sensing (5, 6) is in scope, and for which hardware.
3. The source of every noise, resolution and delay parameter (datasheets,
   calibration), before any emulation is built.
4. Classification of the controller-internal topics
   (`controller_state`, controller-manager introspection) listed in the
   audit.
5. Whether signal 3 is modelled at all without a calibrated current model.

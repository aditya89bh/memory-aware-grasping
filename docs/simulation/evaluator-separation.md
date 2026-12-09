# Evaluator data separation

Status: commit 19 (WP-F) of assignment 02; separate-domain prototype added
in assignment 03A, commit 03. This page defines what a policy may observe in the
simulation and what is evaluator-only. It also records how the separation
is checked and which stronger options were investigated.

**This is not a security mechanism.** The separation is a naming convention
checked by tests. Any process on the ROS 2 graph can subscribe to any topic,
including evaluator topics. The tests stop application code from depending
on ground truth by mistake. They do not stop it on purpose.

## Policy-visible observations

Declared in `grasping_simulation/observations.py` (`POLICY_TOPICS`,
`POLICY_INTERFACES`). Application components (the gripper command gateway,
controllers and later policies) may use these and nothing else from the
simulation:

| Topic / interface | Content |
|---|---|
| `/joint_states` | measured position of the actuated joints (velocity and effort NaN) |
| `/dynamic_joint_states` | the exported state interfaces of the actuated joints |
| `/clock` | simulation time |
| `/tf`, `/tf_static` | link transforms from the measured joint positions |
| `/robot_description` | URDF of the gripper |
| `/gripper/command` (action) | `ParallelGripperCommand` to the gateway |
| `/gripper/ready` (service) | gateway readiness |
| `/gripper/command_rejections` | why the gateway rejected a goal |
| `/gripper/command_outcomes` | how a goal ended, with the speed and effort limits applied |

The gateway also uses its controller's action
(`/gripper_controller/...`). That carries commands and controller feedback
(the reference and the measured position), not simulator ground truth.

## Evaluator data

Published only under `/evaluator` (`EVALUATOR_TOPICS`), only by the
simulator node `mujoco_ros2_control_node`:

| Topic | Content | Routed by |
|---|---|---|
| `/evaluator/object_odometry` | grasp object pose and twist (`nav_msgs/Odometry`) | hardware parameter `odom_topic` in `urdf/mujoco_system.xacro` |
| `/evaluator/mujoco_actuators_states` | MuJoCo position, velocity and actuator force share per joint | launch remapping of `/mujoco_actuators_states`, scoped to the simulator node |

Contact forces are read only headless, through MuJoCo, by tests and
benchmarks (`contacts`, `force_control`, `parameter_response`). They are
not on the ROS 2 graph. Object displacement and retention are measured
headless or, through ROS 2, by the evaluator tools below from
`/evaluator/object_odometry`.

### Evaluator tools (assignment 03C)

Services that change the simulated world, for retention evaluation through
the full ROS 2 loop (`EVALUATOR_SERVICES`; client:
`grasping_simulation.ros_evaluation.RosEvaluator`):

| Service | Effect | Available |
|---|---|---|
| `/evaluator/set_free_joint_state` | set the pose and velocity of free bodies: remove the support (move it beside the gripper) | every launch; built-in service of the simulator node, remapped from `/mujoco_ros2_control_node/set_free_joint_state` |
| `/evaluator/apply_wrench` | apply a force to the object for a duration (external load) | `evaluator_tools:=true`: loads `ExternalWrenchPlugin` (`config/evaluator_plugins.yaml`), remapped from `/external_wrench/apply_wrench` |
| `/mujoco_ros2_control_node/reset_world` | restore the loaded scene's initial state (optionally with the object elsewhere), reset the hardware PIDs, keep the simulation time | every launch; with `set_pause` and `step_simulation`, left under the simulator node, where `test_simulation_lifecycle` uses them (`SIMULATOR_SERVICES`) |

With `evaluator_tools:=true` (needs `object`) the scene's pedestal is a
free body (`scenes.SUPPORT_BODY`, 1 kg, same shape) instead of a static
geom. The headless evaluation removes the static pedestal's collisions;
moving the free body away has the same effect: on `cylinder_d50`,
`cube_40` and a 300 g box, both grippers, the displacement under 5 N agreed
within 0.06 mm, and the object's resting drift on the free support was
0.2 mm or less.

These services are privileged, like the evaluator topics: no application
component may call them (`grasping_control`'s boundary test lists
`ros_evaluation` as a ground-truth module). As with topics, this is a
convention checked by tests, not access control; `reset_world`,
`set_pause` and `step_simulation` were already on the graph before 03C.

`ExternalWrenchPlugin` 0.1.4 rotates the requested force by the body's
current orientation, although its message comment says the wrench is in
the world frame. `RosEvaluator.apply_load` therefore converts a world-frame
force into the object's frame at the start of the load; the force then
turns with the object, while the headless `xfrc_applied` load stays in the
world frame. For the small rotations of a retained object the difference
is negligible; for a slipping object it is not.

## Checks

| Test | What it checks |
|---|---|
| `grasping_simulation/test/test_observations.py` | the evaluator and policy sets are disjoint; the xacro's `odom_topic` and the launch remapping lead to declared evaluator topics; the remapping is scoped to the simulator node |
| `grasping_control/test/test_observation_boundary.py` | the package's code, launch files, scripts and configuration name no evaluator topic and import no ground-truth module (`contacts`, `headless`, `force_control`, `parameter_response`, `demo`, `mujoco`) |
| `grasping_control/test/test_observation_boundary_ros.py` | on the running graph, for both grippers: the gateway subscribes only to policy topics, its controller's action topics, `/clock` and `/parameter_events`; no node except the test subscribes to an evaluator topic; each evaluator topic is published, only by the simulator node, and the unremapped name has no publisher; a goal's result carries no measured effort, and its outcome message only the documented fields |
| `grasping_simulation/test/test_evaluator_ground_truth.py` (existing) | evaluator topics carry the expected data |
| `grasping_simulation/test/test_evaluator_tools.py` (03C) | the tools exist only under `/evaluator`; the removable support holds the object at the grasp point, its removal drops an ungrasped object, `reset_world` restores it (with an offset); a lateral load pushes in the world direction; under the reference load a grasped object is measured retained (Robotiq servo) or not (Franka servo) |
| `grasping_simulation/test/test_observations.py` (03A) | every policy topic has a message type; the bridge configuration forwards exactly the policy topics, none of them evaluator data, and needs two different domains |
| `grasping_control/test/test_evaluator_isolation_ros.py` (03A) | with `application_domain`: see [the prototype](#separate-application-domain-prototype-assignment-03a) |

Tests, benchmarks and demos act as evaluators and may read evaluator data.

## Stronger separation

**Separate processes.** Not possible with the current stack. The
`/mujoco_actuators_states` publisher and the odometry publisher live inside
the `mujoco_ros2_control` hardware plugin, which runs in the same
`ros2_control_node` process as the controller manager and the controllers.
Moving them out would need a change to the plugin.

### Separate application domain: prototype (assignment 03A)

A ROS 2 domain is a separate DDS network: nodes in one domain do not
discover topics, services or actions of another. The prototype puts
evaluator data out of reach of a whole domain instead of relying on names.

```
simulation domain (ROS_DOMAIN_ID)                 application domain
  ros2_control_node (simulator, controllers)
  robot_state_publisher, gripper_command_gateway
  /evaluator/*, controller and simulator paths
  policy topics  --------- domain_bridge --------->  policy topics only
```

`gripper_control.launch.py application_domain:=<id>` starts, in addition to
the usual nodes, a `domain_bridge` (`ros-jazzy-domain-bridge` 0.5.0, now
declared in `dependencies.yaml`, `package.xml` and the setup script). Its
configuration comes from `observations.bridge_configuration`, which
forwards `POLICY_TOPICS` (`POLICY_TOPIC_TYPES` gives their message types)
and nothing else. Without the argument nothing changes: no bridge is
started, and every benchmark, regression baseline and existing test runs as
before.

`test_evaluator_isolation_ros.py` (Franka hand, `force_pid`, `cylinder_d50`;
the application domain is reserved with `domain_coordinator`, like the
test's own) checks that, in the application domain:

- no other node has an endpoint on any topic except the policy topics,
  `/parameter_events` and `/rosout`; no low-level path
  (`grasping_control.boundary`) and no service except the bridge's own
  parameter services exist;
- a subscription to each evaluator topic receives nothing in 3 s, while
  the same subscription in the simulation domain receives data;
- `/clock`, `/robot_description` and `/tf_static` (both transient-local)
  arrive, and `/joint_states` arrives with the same stamps and positions
  (at most 1 % of messages missing while both subscribe);
- a goal's `/gripper/command_outcomes` message arrives.

Measured on the development container (2026-12-08; Franka hand, 20 s, four
goals sent during the measurement; one process subscribed in both domains):

| Quantity | Value |
|---|---|
| `/joint_states` messages in the simulation domain / matched in the application domain | 1936 / 1936 |
| added latency, median / 95th percentile / maximum | 0.20 / 1.01 / 26.5 ms |
| `/clock` messages, simulation / application domain | 9500 / 9528 (the second subscriber matched earlier) |

The bridge is not on the control path: the controllers and the gateway stay
in the simulation domain, so commands, simulation time and the control loop
are unchanged.

**Limits of the prototype.**

- **No command path in the application domain.** domain_bridge 0.5.0
  forwards topics from its configuration file. Services need C++ code
  compiled per service type (`DomainBridge::bridge_service<T>`). Actions are
  not supported. `/gripper/command` and `/gripper/ready` are therefore not
  available in the application domain. A policy there can observe but not
  command. Until this is decided, clients command from the simulation
  domain, where the naming convention and its tests remain the only
  separation.
- The gateway itself runs in the simulation domain, because it uses
  controller and simulator services that cannot be bridged. Its isolation
  from evaluator data is still the convention checked by
  `test_observation_boundary*.py`.
- A domain is not access control. Any process started with the simulation
  domain's ID sees everything. The separation stops mistakes, not intent.
- Domain IDs must not collide with other ROS 2 systems on the same network.
  The launch file refuses only an application domain equal to its own.
- One more process; bridged messages are copied once more (about 1 ms at
  the 95th percentile here).

**Alternatives considered.**

| Alternative | Status |
|---|---|
| Names and tests only (`/evaluator` namespace) | kept as the default; checked by the tests above |
| Separate domain with domain_bridge for topics | **prototyped**, opt-in (`application_domain`) |
| Bridging `/gripper/command` with domain_bridge's C++ service API | rejected for now: a new C++ package to bridge the action's three services and two topics, for an interface that is not final |
| A Python relay node with one context per domain (an action server in the application domain forwarding to the gateway) | deferred: a second action server would duplicate the gateway's acceptance, cancellation and deadline semantics; to be designed with the approved application interface |
| SROS2 access control (permissions per topic) | not adopted: key and permission management for a simulation; would be the mechanism for real access control |
| Separate processes for simulator ground truth | not possible without an upstream change (above) |

Decision outstanding: whether application components (policies) will run
in their own domain, and if so how the command interface is exposed there.
This belongs with the approved application interface.

## The remapping deprecation warning

`controller_manager` logs, twice per start:

> The use of remapping arguments to the controller_manager node is
> deprecated. Please use the '--controller-ros-args' argument of the spawner
> ...

`ros2_control_node` passes all `-r` arguments of its command line to the
controller manager and its controllers. The suggested `--controller-ros-args`
applies to controllers only, but the topic to move is published by the
hardware plugin on the node `mujoco_ros2_control_node`. `mujoco_ros2_control`
0.1.4 hard-codes that topic name and offers no parameter for it (the
object odometry topic has one, `odom_topic`, and uses it). A command-line
remapping is therefore the only way to move the topic, and the warning
cannot be removed without a change upstream.

What changed in commit 19: the remapping now names the node
(`mujoco_ros2_control_node:/mujoco_actuators_states:=...`), so it applies to
the simulator's own publisher only, and not to the controllers that receive
the forwarded arguments. The warning remains. The remapping is built from
`observations.EVALUATOR_REMAPPINGS`, so the launch file and the declaration
cannot drift apart.

## Limitations

- A convention checked by tests, not access control (see above). The
  opt-in application domain removes evaluator data from that domain, but
  not from the simulation domain, where the gateway and clients run.
- The static check covers `grasping_control` only. Future application
  packages must add themselves to the same checks.
- `/dynamic_joint_states` and the controller's action feedback are
  policy-visible. They contain only measured joint state and the
  controller's own reference.

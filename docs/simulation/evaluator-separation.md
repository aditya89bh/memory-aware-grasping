# Evaluator data separation

Status: commit 19 (WP-F). This page defines what a policy may observe in the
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

Contact forces, object displacement and retention are read only headless,
through MuJoCo, by tests and benchmarks (`contacts`, `force_control`,
`parameter_response`). They are not on the ROS 2 graph.

## Checks

| Test | What it checks |
|---|---|
| `grasping_simulation/test/test_observations.py` | the evaluator and policy sets are disjoint; the xacro's `odom_topic` and the launch remapping lead to declared evaluator topics; the remapping is scoped to the simulator node |
| `grasping_control/test/test_observation_boundary.py` | the package's code, launch files, scripts and configuration name no evaluator topic and import no ground-truth module (`contacts`, `headless`, `force_control`, `parameter_response`, `demo`, `mujoco`) |
| `grasping_control/test/test_observation_boundary_ros.py` | on the running graph, for both grippers: the gateway subscribes only to policy topics, its controller's action topics, `/clock` and `/parameter_events`; no node except the test subscribes to an evaluator topic; each evaluator topic is published, only by the simulator node, and the unremapped name has no publisher; a goal's result carries no measured effort, and its outcome message only the documented fields |
| `grasping_simulation/test/test_evaluator_ground_truth.py` (existing) | evaluator topics carry the expected data |

Tests, benchmarks and demos act as evaluators and may read evaluator data.

## Stronger separation: investigated, not adopted

**Separate processes.** Not possible with the current stack. The
`/mujoco_actuators_states` publisher and the odometry publisher live inside
the `mujoco_ros2_control` hardware plugin, which runs in the same
`ros2_control_node` process as the controller manager and the controllers.
Moving them out would need a change to the plugin.

**A separate DDS domain for evaluator data.** Possible in principle with
`domain_bridge` (`ros-jazzy-domain-bridge` 0.5.0 is available, not
installed). The simulator would run in an evaluator domain, and a bridge
would forward only the policy-visible topics, the gateway's action and
service, and `/clock` to the application domain. Every action and service
must be bridged explicitly, and the bridge adds latency to the control path
and to sim time. Not prototyped. This is an outstanding architecture
decision for when policies that must not see ground truth exist.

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

- A convention checked by tests, not access control (see above).
- The static check covers `grasping_control` only. Future application
  packages must add themselves to the same checks.
- `/dynamic_joint_states` and the controller's action feedback are
  policy-visible. They contain only measured joint state and the
  controller's own reference.

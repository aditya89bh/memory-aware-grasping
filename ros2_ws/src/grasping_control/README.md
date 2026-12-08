# grasping_control

Internal gripper command layer used by the simulation. It sits between a
client and the gripper controllers and refuses commands that must not reach
an actuator.

**Temporary and replaceable.** The common gripper interface and the final
application architecture are designed separately; nothing here is a final
application-level message, action or API.

| Module | Purpose |
|---|---|
| `validation` | structural and numerical validation of a gripper command |
| `limits` | gripper-specific ranges from `config/grippers.yaml`; out-of-range commands are rejected, never clipped |
| `readiness` | readiness assessment: controller action server, controller state, joint state freshness |
| `execution` | the outcomes a goal can end in (`succeeded`, `canceled`, `preempted`, `timeout`, `execution_failed`) |
| `trajectory` | trajectory backend: reference ramp at the commanded speed, and the reached / stalled decision |
| `gateway` | `gripper_command_gateway` node: `/gripper/command`, `/gripper/ready`; validates goals, applies the effort limit (PID output clamp) and executes accepted goals with bounded deadlines |
| `boundary` | the supported command interfaces and the low-level controller and simulator paths only the gateway may use (not access control) |
| `capabilities` | what a gripper with a backend can be commanded with and observe (commandable, observable, estimated, unavailable, evaluator-only); internal and replaceable |
| `units` | unit conversions with a defined relationship (m and mm, aperture and finger position, calibrated monotonic mappings); never force to torque |
| `adapters.common` | adapter base: binds a capability profile, checks commands against the gripper's limits, reports each observed quantity as measured, estimated, stale, missing, invalid or unavailable (never zero-filled); internal and replaceable |
| `adapters.franka` | Franka hand adapter: total aperture to and from `finger_joint1` |
| `adapters.robotiq` | Robotiq 2F-85 adapter: pad opening to and from the driver angle with the offline calibration `config/robotiq_2f85_aperture.yaml` (an estimate in contact) |
| `adapters.gateway_client` | sends an adapter's native command to `/gripper/command` |
| `application.records` | typed, immutable application records: native parameters with their physical quantity, grasp commands (requested and resolved), command results (execution status only), grasp outcomes and trial records (diagnostic, not memory) |
| `application.protocol` | the common gripper protocol (`GripperProtocol`, `CommandHandle`): open, move, grasp, release, get_observations, get_capabilities; hold and stop unsupported until validated; refusals raised before any motion |
| `application.capabilities` | the application's view of a profile: supported operations (and why not), command parameters with semantics, units, ranges and defaults, translated limits, available observations and backend restrictions; built from `capabilities` and the adapter, no data of its own |
| `application.session` | `GripperSession`: binds one adapter, its profile, a command transport (the gateway), an observation source and the execution state; implements `GripperProtocol` without blocking; one active command per gripper; refuses commands while its own aperture observation is not current (stale, missing or invalid) |
| `application.resolution` | resolves a requested command into a validated native one: explicit defaults (recorded), the gripper's own speed and effort quantities only, no clipping, budget within the gateway's execution timeout; reuses the gateway's limit validation |
| `application.grippers` | creates the adapter and session for a gripper identifier (the Robotiq with its offline aperture calibration), so policies never import a gripper-specific class |
| `application.testing` | test doubles of the session's transport and observation source (tests only) |
| `application.execution_status` | classifies how a command ended (succeeded, rejected, aborted, canceled, timeout, unknown) from the gateway's status, outcome and flags; a late response is never an on-time success; says nothing about an object |
| `application.evidence` | structured outcome evidence: source, type, indication, validity, window, clock, rule version; built from gateway results and joint-state readings only; no sensor is invented |
| `application.classifier` | evidence-based grasp outcome (success, failure, unknown) with a versioned rule set; completion and stalls never establish success, cancellation and timeout never establish failure, evaluator evidence is refused |
| `application.state` | the session's operating state (idle, validating, executing, holding, cancel pending, recovery required) with an explicit transition table and history; separate from command results; one command at a time, no implicit preemption; after a grasp only an explicit release is accepted; an unresolved command requires explicit recovery |
| `application.deadlines` | bounded commands: acceptance, execution, terminal-response and cancel bounds on a monotonic clock; a late acceptance or result is kept and marked late (never an on-time success); no terminal response within the bound ends the command UNKNOWN; checked by `GripperSession.poll` from a timer, never by blocking |
| `application.motion` | whether the fingers are verified stationary: current aperture readings over a window within a tolerance (no backend reports velocity); a cancelled or timed-out command without verified stationary fingers is unresolved and requires explicit recovery, which itself requires verified stationary fingers; nothing is released |
| `application.operations` | hold, stop and release: semantics, findings and blockers; only validated operations are advertised (a profile cannot add one); release is explicit and never automatic; hold and stop are unsupported (no stop interface, cancelling only ends the active goal, controller deactivation is not a stop) |
| `application.ros` | ROS 2 implementations: `GatewayTransport` (asynchronous `/gripper/command` goals joined with `/gripper/command_outcomes`, readiness polled from `/gripper/ready`), `JointStateSource` (`/joint_states` with the node clock) and `bind_session` (the deadline timer); no custom messages |
| `application.profiles` | the conventional baseline's fixed, versioned profiles (`config/conventional_profiles.yaml`): per gripper, backend and declared object category, the open and closing apertures, native speed and effort, command deadline, observation window, retries (physical always 0) and recovery action; checked by resolving their commands as the session would; speed and effort tuned on development objects only and frozen (`benchmarks/conventional_baseline_tuning`, preliminary) |
| `application.selection` | deterministic profile selection by gripper, backend and the declared object category (explicit fallback; unsupported configurations rejected); `TaskContext` accepts declared task inputs only, so no simulator property can reach the selection |
| `application.conventional` | the conventional baseline controller: capabilities, profile selection, validation of every command before motion, open, grasp, a bounded observation window (the last target stays commanded: not a verified hold), outcome classification, a diagnostic record, and a release only when the task asks; fixed parameters, no adaptation, bounded waits outside executor callbacks |
| `application.recording` | diagnostic trial records as JSON Lines (`conventional-grasp-record/1`): commands as requested, resolved and sent, results, the observation series, outcome and evidence, retries and errors, and run metadata (git commit, configuration hashes, seed); written only, never read back (no retrieval); no evaluator data |
| `application.node` | the `conventional_grasp` node: runs a fixed number of conventional trials on one gripper through the gateway, records them (JSON Lines) and exits (0 every trial ran, whatever its outcome; 1 configuration; 2 not ready; 3 stopped because the session requires recovery); declared object category, gateway and joint-state names and namespace are parameters; trajectory backend only; no custom messages |
| `ros_testing` | test helpers: wait for `/gripper/ready`, wait at rest, send a command |

Launch: `ros2 launch grasping_control gripper_control.launch.py system:=<gripper>`.
Conventional grasping application (force_pid simulation, trajectory backend):
`ros2 launch grasping_control conventional_grasp.launch.py system:=<gripper> [object:=<name>]
[object_category:=<category>] [trials:=<n> release_after:=true] [record_file:=<path>]
[namespace:=<ns>] [simulation:=false]`. `object` places a simulated object;
`object_category` is what the task declares to the application. `ros2 launch`
itself returns 0; the node's exit status is in its log.
Design and bypass paths: [docs/simulation/control-hardening.md](../../../docs/simulation/control-hardening.md).
Results of the hardening work: [docs/simulation/control-hardening-results.md](../../../docs/simulation/control-hardening-results.md).
The package uses only policy-visible observations
([docs/simulation/evaluator-separation.md](../../../docs/simulation/evaluator-separation.md)).

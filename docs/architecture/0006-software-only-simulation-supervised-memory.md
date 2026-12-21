# 0006: Software-only scope and simulation-supervised experience memory

Status: approved by the project owner (assignment 05E–05F).
Decision date: 2026-12-15.
Base: `engineering/closing-axis-observability` at `dc8ed0cc995878838d095bd2703bdf0fc6036cea`.
Supersedes, explicitly and only where stated in section 7: parts of
[0005](0005-memory-aware-grasp-controller.md) section 3 and of the
[experimental protocol](memory-aware-experimental-protocol.md) sections
3.3 and 4. Neither document is edited; every other requirement in them
stands.

## 1. The original objective

The project asks whether **existing industrial grippers can be improved
through software alone**: adaptive reasoning over the observations the
gripper already provides, plus a persistent experience memory that
recommends initial grasp parameters from past trials. The memory-aware
controller (0005) is that software layer. It changes only the initial
effort, within ±20 % of the frozen adaptive baseline, and it never
changes the low-level control architecture.

## 2. Why external sensor development is discontinued

0005 required every outcome that supports a memory recommendation to be
established by *direct* evidence, and the application has no direct
retention sensor. Assignments 05B to 05D therefore investigated external
sensing (bench lasers, break-beams, a third laser, joint evidence):

- 05C found four false successes and four false failures with the two
  bench lasers;
- 05D showed that a closing-axis laser pair could close the Franka gap,
  that no tested configuration observes the Robotiq closing axis, and
  that a formal validation was still required.

The effort spent on sensing now exceeds its value to the research
question, which concerns software on **existing** grippers. Adding
sensors changes the hardware, so it answers a different question.
External sensor development (lasers, break-beams, cameras, extra tactile
sensors) is discontinued. **All investigations, code and results are
preserved** as negative and partial results. The 05D protocol
`closing-axis-validation/1` stays declared and unrun.

## 3. Partial observability is a research constraint

At run time the controller observes only what the gripper provides:

- joint positions;
- the gateway's command results;
- the derived measurements already approved (04B adaptive sensing);
- the task's declared context.

From these the application cannot observe whether the object was
retained. Its outcome stays `unknown`, as before, and **`unknown` remains
a valid application outcome**: nothing in this decision turns it into
success or failure at run time.

## 4. Online observations versus offline supervision

| | online (the running controller) | offline (supervision of the history) |
|---|---|---|
| what | gripper observations, gateway results, declared task context | the MuJoCo evaluator's criterion v2 classification of a **completed** trial |
| when | during the current trial | after the trial, by a separate process, before the history is frozen |
| who reads it | the controller and the advisor | the labelling process; the memory reads only the resulting historical label |
| allowed into decisions | yes | only as the outcome label of **past** trials, through a separately versioned eligibility policy |

Rules:

- **Current trial.** The current trial's evaluator data never reach the
  running controller. The evaluator's topics and files are not readable
  by the application, and the history is frozen and read-only during
  evaluation.
- **What may leave the evaluator.** Only the outcome label (retained or
  not) of past trials, its validity and its provenance. Raw object poses,
  hidden object properties, contact forces and evaluator measurements
  never become memory features, policy inputs or retrieval attributes.
- **Kept apart.** The application-observed outcome and the supervisory
  label are separate fields with separate provenance. A supervisory label
  is never represented as a hardware observation, a sensor reading or a
  confirmation.
- **Invalid evaluations.** A trial whose v2 evaluation is invalid, or has
  no reference, receives no usable label. It is never eligible as
  supervised evidence.

## 5. Why simulation supervision is acceptable for this arm

The comparative question is whether **retrieving past outcomes**
improves the initial effort choice relative to the frozen adaptive
controller and to a matched fixed effort chosen from the same history.
That question needs past outcomes. In simulation, criterion v2 gives
them reproducibly and independently of the controller.

This is **simulation-supervised experience learning**: the history is
labelled by a simulator-side evaluator, the way a laboratory test bench
would label it. It is **not** autonomous physical-world experience
collection, and it is described that way everywhere. The matched
comparator reads the same labels, so any advantage of memory cannot
come from the labels alone.

## 6. Limitations for physical deployment

- **No ground truth on real hardware.** A deployed gripper has no
  evaluator. Physical deployment would need a supervision source (an
  operator, a downstream task check, a test cell), which is exactly what
  05A's confirmation contract models.
- **Effects may not transfer.** Results hold for the simulated grippers,
  objects and loads only. No claim is made about physical accuracy,
  physical grasp performance, or transfer between grippers.
- **Simulation bias.** Criterion v2's thresholds and the simulator's
  contact model shape the labels. A policy that exploits simulator
  artefacts would look better than it is. The matched comparator and the
  frozen adaptive baseline control for effects that need no memory.
- **Calendar time.** Retrieval assumes the history was gathered under the
  same conditions as the queries. Wear and drift are not modelled.

## 7. What is superseded, and how

| requirement | where | now |
|---|---|---|
| only direct evidence (a retention measurement or an authorised direct confirmation) may support a recommendation | 0005 §3; `memory-eligibility/1` | **kept for the original arm.** A separately versioned policy, `memory-eligibility/2+sim-supervised`, also accepts valid offline simulation-supervised labels of past trials, for **this experimental arm only** |
| the evaluator is never a confirmation source | 0005 §3; `outcome-confirmation/1` | **unchanged.** Supervisory labels are a separate record kind, not confirmations |
| the history's outcomes come from authorised confirmations ingested before the freeze | protocol §3.3, §4 | for this arm, from the offline labelling process (`offline-supervision/1`) before the freeze; the confirmation route stays available and unused |
| the collection configuration `experience-collection-config/1` 1.0.0, `declared` | `config/experience_collection.yaml` | unchanged and still `declared`. The run uses a distinct configuration, `simulation-supervised` 1.0.0, with the same grid |
| matched comparator: confirmed successes only | `adaptive-matched-fixed-comparator/1` | unchanged for the original arm. This arm counts supervised successes under the same rule |

Retention criterion v2, the frozen controllers, the selection
configuration 1.0.0 (similarity, gates, medoid, band) and the leakage
rules of protocol §8 are unchanged.

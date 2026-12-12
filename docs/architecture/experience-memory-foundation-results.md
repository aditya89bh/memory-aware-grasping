# Experience memory foundation: results

Engineering assignment 04C ("Experience Memory Foundation"), branch
`engineering/experience-memory-foundation`.

This page is a results record, **not** an architecture specification. It
records what was built, what was measured and what is still open. Every
experience in it comes from the MuJoCo simulation through ROS 2; none is a
claim about real hardware.

## Branch

Created from the final 04B head `b6a762e` of
`engineering/adaptive-grasp-controller` (see
[adaptive-controller-results.md](adaptive-controller-results.md)). Nothing
was merged into `main`, and the research branch was not touched.

## Commits

| Task | Commit | |
| --- | --- | --- |
| C25 | `eeeb070` | context models (ordered before C24, which is built from them) |
| C26 | `107830f` | outcome evidence and reliability |
| C24 | `baea731` | the versioned experience schema |
| C27 | `700675b` | conversion; the C24-C26 schema tests land here because their fixtures are built through the converter |
| C28-C33 | `2160208` | interface, SQLite store, versioning and migrations, integrity, store tests, filtering (combined: the interface's reference semantics are tested against the SQLite implementation) |
| C34-C36 | `b2b6ff3` | similarity, ranking, compatibility and reliability (one module, one test file) |
| C37 | `52c7a00` | optional recording: conventional node, launch argument, benchmark option |
| C38 | `9fc526a` | full-pipeline tests, including a ROS 2 launch test |
| C39 | `f3d5fb3` | colcon and CI registration |
| additional | `f8f5d33` | a recording run through the benchmark and a store inspection tool |
| C40 (04C part) | this page | results record |

## Summary

The experience memory records what the **application** knew about each
finished grasp trial, stores it in SQLite and retrieves past experiences with
an explainable structured similarity. It does not take part in grasping:

- no controller reads it: a static test checks that, inside the
  `grasping_control` package, only the conventional node imports it, and
  only to write after a trial; outside the package only the benchmark
  harness writes to it (`--experience-db`), and nothing reads it during a
  trial;
- retrieval returns past experiences and explanations, never a parameter or
  a recommendation;
- experiences never cross from one gripper to another;
- recording is optional, disabled by default, runs after each trial from the
  finished record, never raises, and does not change any decision (tested on
  both grippers with repeated trials);
- no evaluator measurement, evaluator label, scenario name or simulator
  ground truth is ever in an experience or in the database (tested on the
  database's full SQL dump);
- `unknown` outcomes stay `unknown`; a definite label needs a direct,
  measured retention measurement, which the current simulation does not
  provide. All experiences recorded today are therefore `unknown`, with
  `indirect` reliability. This is a property of the available sensing, not
  of the memory.

## Package

`ros2_ws/src/grasping_control/grasping_control/memory/` (pure Python; SQLite
from the standard library; no new dependency):

| Module | Task | Contents |
| --- | --- | --- |
| `context.py` | C25 | `ContextValue` (declared, measured, estimated, unavailable), object and environment context models |
| `evidence.py` | C26 | `OutcomeEvidence`, `Reliability`, `EvidenceItem`, `MeasurementValidity` |
| `experience.py` | C24 | `Experience` (schema `grasp-experience/1`) and its parts; strict `experience_from_dict` |
| `conversion.py` | C27 | trial record → experience |
| `store.py` | C28, C33 | `ExperienceStore` protocol, `ExperienceFilter`, errors |
| `sqlite_store.py` | C29-C31 | `SqliteExperienceStore` |
| `similarity.py` | C34-C36 | `similarity`, `compatibility`, `rank` |
| `recording.py` | C37 | `ExperienceRecorder` |

## Experience schema (C24-C26)

`grasp-experience/1` (`memory.experience`): one experience per finished
trial.

| Part | Contents |
| --- | --- |
| identity | `experience_id` = `exp-` + SHA-256 of (source record hash, converter)[:32]: the same record always gives the same id. `trial_ref` = `trial-` + SHA-256 of (trial id, start wall stamp, start monotonic stamp)[:24]: opaque, because a harness may name trials after evaluation scenarios. `recorded_at` |
| hardware | gripper, backend, hardware configuration id, effort quantity and unit, speed quantity and unit, sensing calibration |
| `object_context`, `environment_context` | per attribute a `ContextValue` with a source: `declared`, `measured`, `estimated` or `unavailable` (no value). Object: category, width, contact aperture, mass, friction, shape. Environment: support, external load, execution. Only what the application was told or measured itself; nothing hidden from it is filled in |
| parameters | initial and final parameters in native units |
| `observations` | what the application observed (samples, invalid samples, settled aperture, potential contact and loss indications); `None` means "not assessed" (the conventional policy does not assess contact) |
| `adaptive_actions` | every effort adjustment requested and how it was answered (`applied`, `refused`, `deadline_expired`, `late`, `not_sent`), or the decision to retain the parameters |
| `execution` | how each command ended, the termination, the final state |
| `outcome` | the application's label (`success`, `failure`, `unknown`) with its evidence items and reliability (`direct`, `indirect`, `none`) |
| `measurement_validity` | whether the observations were usable, and why not |
| `provenance` | software commit, configuration versions and hashes, converter version, source record schema and SHA-256 |

Evidence rules (`memory.evidence`, C26): `success` or `failure` is
accepted only with direct, measured `object_retention` evidence that
indicates it. Command completion, a stalled closing, an aperture series or
the absence of a loss indication never strengthen `unknown`. Evidence
whose source is the evaluator is refused. Reliability is computed from the
evidence and checked.

## Conversion (C27)

`memory.conversion.convert` reads the application's trial record
(`conventional-grasp-record/2`, either policy) field by field. It never
reads the evaluator's files, refuses a record whose evidence names the
evaluator (`PrivilegedDataError`), drops the readable trial and command ids
and the task's free-text notes and the harness metadata, and keeps the
source record's hash for traceability. Unknown values stay unavailable.

## Storage (C28-C31)

`memory.store.ExperienceStore` is the database-independent interface:
`insert`, `get`, `find(ExperienceFilter)`, `count`, `delete(id, reason)`.
`ExperienceFilter.matches` is the reference semantics; the SQLite store's
SQL must agree with it (tested).

`memory.sqlite_store.SqliteExperienceStore` (Python's `sqlite3`; no new
dependency):

- WAL journal, `synchronous=FULL`, foreign keys, 5 s busy timeout;
- every write is one `BEGIN IMMEDIATE` transaction, rolled back on any
  error: an interrupted write leaves no partial experience;
- tables `meta`, `experiences` (indexed columns plus the canonical JSON
  payload and its SHA-256), `experience_dimensions`,
  `experience_evidence`, `deletions`; indexes on gripper and backend,
  hardware configuration, category, outcome, recorded time, dimension
  name and evidence type;
- every read verifies the payload hash and schema (`IntegrityError`);
- duplicates: the identical experience again is `already_stored`; the same
  id or trial reference with other content is refused
  (`DuplicateExperienceError`);
- deletions are explicit, need a reason and are recorded.

Versioning (C30): `meta` holds the database schema version (2) and the
experience schema. A version 1 file migrates to 2 in one transaction (new
tables and indexes, backfilled from the stored payloads). A newer version,
another application's database or another experience schema is refused
and the file left unchanged.

## Retrieval (C33-C36)

- Filtering (C33): gripper, backend, hardware configuration, declared
  category, required available dimensions, declared execution, evidence
  type, outcome label, observation validity, software commit, compatible
  schema, limit.
- Similarity (C34, `memory.similarity`): weighted structured components.
  Category, shape and environment attributes are exact matches (1 or 0);
  width, contact aperture, mass and friction score
  `max(0, 1 - |a - b| / scale)`. An attribute unavailable on either side is
  **missing**: its component is 0 and its weight stays in the denominator,
  so a missing attribute never raises similarity. `coverage` is the share
  of the weight that could be compared. No embeddings, vector database or
  language model.
- Ranking (C35): `rank(query, experiences, k)` returns the top-k compatible
  experiences by score (ties by recency, then id), each with its id,
  components, missing attributes, compatibility, reliability, stored
  outcome label and reasons, and lists the rejected ones with reasons.
  Weights and scales (`structured-similarity/0`) are provisional and
  untuned; their version is recorded with every result.
- Compatibility and reliability (C36): an experience is rejected when its
  gripper or backend differs (no cross-gripper transfer), its effort or
  speed semantics differ, its hardware configuration is unsupported, its
  schema is incompatible, its observations were invalid or its reliability
  is `none`. Success, failure and unknown are reported as stored and play
  no part in the score. The result carries the note that it is no
  recommendation.

## Recording (C37)

`memory.recording.ExperienceRecorder` converts a deep copy of a finished
trial record and stores it; it never raises (a failure is reported and
logged). Disabled by default:

- the conventional node: parameter `experience_db` (launch argument of the
  same name; empty by default);
- the adaptive benchmark: `--experience-db <file>`.

No controller holds a reference to the recorder or the store; recording
happens after the trial's record is written.

## Tests and CI (C32, C38, C39)

- 94 new unit tests in five files (`test_experience_schema`,
  `_conversion`, `_store`, `_similarity`, `_pipeline`), registered with
  `ament_add_pytest_test` (99 tests reported by `colcon test`, which
  counts parametrised cases). Store tests: restarts, duplicates, failed
  inserts and deletes at three fault points, a process killed mid-write,
  a tampered payload, rows of another schema, database errors, a file that
  is not a database, the v1 to v2 migration with its data, incompatible
  and foreign databases left unchanged, two concurrent writers, exact
  filters, UNKNOWN preserved.
- Pipeline tests: the adaptive controller makes the same decisions with
  and without a recorder on both grippers; no controller module imports
  the memory and the memory imports no controller or simulator module;
  the database's SQL dump holds no evaluator or scenario information;
  recording failures are reported, never raised; the trial record is not
  modified.
- Launch test `test_experience_recording_ros`: the conventional node with
  `experience_db` records two trials per gripper through ROS 2; the trials
  are the frozen baseline's; the store holds one traceable experience per
  trial (`unknown`, indirect); no evaluator data and no readable trial id
  in the dump. It runs in the repeated launch-test job.
- Full unit suite 940 passed; repository tests 72 passed; lint clean.
  The frozen conventional baseline is still reproduced by the CI job
  (`benchmarks/conventional_baseline_tuning`); no timing assertion was
  changed. CI runs 48702204399 (`f3d5fb3`) and
  48702616395 (`f8f5d33`): both jobs green, every launch test passed three
  times.

## Recording run

`results/experience_memory/recording_run`: the adaptive benchmark with
`--experience-db`, both policies, the demo's 16 development trials.

| | |
| --- | --- |
| experiences | 16 (8 per gripper, 8 per policy), all inserted |
| outcome labels | 16 `unknown` |
| reliability | 16 `indirect` |
| evidence types | command execution, aperture series, task context (16 each); no object retention |
| available object attributes | declared category, estimated contact aperture; width, mass, friction and shape **unavailable** |
| evaluator or scenario words in the SQL dump | none |

Retrieval for a query built from a stored conventional experience
(hardware plus the declared category): every compatible experience of
the same category scores 0.18 with coverage 0.18 (only the category could
be compared; the query has no measured aperture, and width, mass,
friction and shape are unknown on both sides). The other gripper's 8
experiences are rejected (gripper, effort and speed semantics, hardware),
and so are the same gripper's adaptive experiences, because their hardware
configuration includes the sensing calibration and the default supported
set is the query's own configuration.

## Findings

- The memory works as a record: every trial can be stored, retrieved,
  filtered and explained, with nothing the application did not know.
- **It cannot yet tell good grasps from bad ones.** Without a retention
  sensor every outcome is `unknown`; success and failure need direct
  evidence that the simulation's application side does not have. The
  evaluator's labels exist but must not enter the memory.
- **It cannot yet tell objects apart beyond their declared category.** The
  application knows the category and, after the grasp, an estimated
  contact aperture; width, mass and friction are never known to it. With
  the provisional weights every same-category experience ties.
- Hardware configuration includes the sensing calibration, so conventional
  and adaptive experiences of one gripper do not match by default.

## Decisions required before a memory-aware controller

1. **Outcome evidence.** Which evidence may label an experience `success`
   or `failure`: a simulated retention sensor (an instrumented signal, as
   04A's touch sensors), an operator or task-level confirmation, or none
   (then a controller can only learn from indirect indications).
2. **Object description.** Which attributes the application may declare
   or measure before a grasp (width, mass, shape from a task or a vision
   system), and with which provenance; without them retrieval is by
   category only.
3. **Similarity weights and scales.** `structured-similarity/0` is
   untuned; how they are set (and on which split) needs a predeclared
   procedure, as the controller tuning had.
4. **Hardware compatibility.** Whether experiences recorded under a
   different sensing calibration or policy configuration may be used.
5. **What retrieval may change.** Which parameters (hold effort, approach
   speed) a memory-aware controller may set from past experiences, within
   which bounds, and how it falls back when nothing compatible exists.
6. **Retention and deletion policy** for stored experiences (the store
   supports explicit, recorded deletion only).

Nothing here changes a grasp decision. The memory-aware controller is not
implemented; it awaits an approved architecture.

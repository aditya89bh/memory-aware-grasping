# Operator-confirmation pilot: instructions

Thank you for annotating. You will judge, for each recorded trial, whether
the gripper **kept hold of the object**. Your judgement is the only input:
please do not look for, ask for or use any other result about these trials
(the evaluation results are sealed and are not part of this package).

## What you receive

- `P01.mp4` ... one video per trial, played in real time. The band at the top
  shows the trial id, the elapsed time and the bench's phase:
  1. *at rest on the support*: the object stands on a small grey support
     between the open fingers;
  2. *grasping*: the gripper closes on the object;
  3. *support removed*: the support is taken away; only the fingers hold
     the object;
  4. *load applied*: a pull, a push or a twist acts on the object for about
     1 s, as stated in the band and in `manifest.json` (downward, sideways,
     toward one finger, or a tilting or twisting torque; loads differ
     between trials, and some are much larger than others);
  5. *after the load*: 0.5 s without load;
  6. *end of trial*.
- `Pxx_contact_sheet.png`: four still frames of the same trial (rest,
  grasped, end of load, end of trial), to compare positions.
- `manifest.json`: the trial list with the gripper, the load and the
  file checksums.
- `annotations_template.csv`: copy it to `annotations.csv` and fill in one
  row per trial.

The recordings are **rendered from a simulation**, not filmed. Judge what
you see; do not guess what the simulation "meant".

## The criterion

**Success**: from the moment the support is removed until the end of the
trial, the object stays in the hand, and it does not visibly move relative
to the fingers by more than about **5 mm** (about the thickness of a
pencil) in any direction. Small settling within that limit is a success.

**Failure**: the object drops, is pushed or pulled out of the fingers,
ends resting on something other than the fingers, or visibly moves by
more than about 5 mm relative to the fingers at any time after the support
is removed (including a lift or slide caused by the fingers closing).

**Unknown**: you cannot tell, for example because the object is hidden by
the fingers at the decisive moment, the video is unclear, or the movement
is close to the limit. Choosing *unknown* is correct whenever you are not
sure; it is never counted as a success.

## Filling in `annotations.csv`

| Column | Allowed values |
|---|---|
| `pilot_id` | as given (do not change) |
| `annotator_id` | your short identifier, letters, digits or `_` (the same for every row) |
| `outcome` | `success`, `failure` or `unknown` |
| `observed_failure_phase` | for a failure: `grasp`, `support_removed`, `load` or `after_load` (when you first saw it fail); otherwise `none` |
| `confidence` | `high`, `medium` or `low` |
| `annotated_at_utc` | when you judged the trial, ISO 8601 with offset, e.g. `2026-12-15T10:42:00+00:00` |
| `note` | optional, free text (what you saw) |

Watch each video at least once in full; rewatch as often as you like. Judge
each trial on its own. Do not edit the videos or the manifest. Return
`annotations.csv` only.

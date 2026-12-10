# Adaptive development run 1: invalidated by a controller defect

Frozen adaptive configuration 1.0.0, all 360 development scenarios, at
commit cee4973. Kept as recorded; not used for the comparison.

franka_hand retained 145/180 against the comparator's 167/180. 29 Franka
trials ended `contact_during_approach` on small objects (25-40 mm,
declared `small`, approach target 50 mm), which the fingers cannot touch:
every one then lost the object under load (no grasp was started).

Cause (decisions and observations in application.jsonl.gz): the opening's
result arrived while the fingers still settled (about 90 micrometres past
the opening, tolerance 50); the approach's start sample was taken then,
so the stall detector counted that settling as motion and the next 50 ms
without motion (the approach trajectory had not started yet) as a stall.
A potential contact during the approach (a move) ends the trial by
design. It depends on command start latency: the tuning run of the same
configuration had none.

Fixed in the next commit (a closing command starts from fingers at rest;
unit test with a settling start and a delayed trajectory). The adaptive
development run is repeated with the fix; the configuration is unchanged.

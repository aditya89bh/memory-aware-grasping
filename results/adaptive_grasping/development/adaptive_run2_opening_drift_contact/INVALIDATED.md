# Adaptive development run 2: invalidated by a controller defect

Frozen adaptive configuration 1.0.0, all 360 development scenarios, at
commit b81415e (with the rest-wait fix of run 1). Kept as recorded; not
used for the comparison.

franka_hand retained 148/180 against the comparator's 167/180 (robotiq_2f85
157/180 against 161/180). 23 Franka trials still ended
`contact_during_approach` on small objects that the fingers cannot touch.

Cause (decisions and observations in application.jsonl.gz): the opening
overshoots (to about 28.7 mm per finger) and the fingers then creep back
open; the rest-wait sees them at rest and the approach starts, but its
trajectory does not move the fingers for about 200 ms. The contact
monitor counted the remaining opening-direction creep since the start
sample as "moved", so the following 50 ms without motion was a stall.

Fixed in the next commit: stall detection arms only after motion toward
the commanded target beyond the stall tolerance (unit test with
opening-direction drift and a pause). The adaptive development run is
repeated with the fix; the configuration is unchanged.

# Superseded: first scenario-v2 run (inertial anchored support)

The first run of scenario set v2 (552 development and validation trials,
ROS 2, and the aligned headless run), made with the anchored support of
commit `fe0a975`: gravity-compensated, joint armature 1000, no damping.

It is **superseded** and kept only as a record. Finger contact slowly
accelerated that support, which kept its momentum and threw the object
out of 8 Franka grasps (0.16 to 4.5 m), so its classifications mix
simulation failures with gripper behaviour. The support was replaced by
a damped one (commit `8e9ae1e`), and criterion v2 now classifies
non-physical grasps (peak object speed above 2.5 m/s) as invalid
evaluations (commit `e280cbd`); these records predate both and lack that
measurement.

The current v2 results are in `../v2_development_validation/`. See
docs/architecture/experimental-methodology-hardening-results.md.

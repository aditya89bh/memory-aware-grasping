# Benchmarks

Benchmark definitions and runners.

- [`gripper_parameter_response/`](gripper_parameter_response/README.md):
  response of the simulated grippers to target position, speed, effort and
  grasp object (headless, deterministic).
- [`conventional_baseline_tuning/`](conventional_baseline_tuning/README.md):
  fixed speed and effort of the conventional grasp baseline, chosen on
  development objects and reported on held-out objects with the evaluator's
  retention criterion (headless, deterministic, preliminary).
- [`ros_retention/`](ros_retention/README.md): retention of the frozen
  conventional baseline measured through the full ROS 2 and MuJoCo loop on
  the experimental scenarios (development and validation splits), with
  application and evaluator records kept apart.

Benchmarks comparing gripping strategies (phase P17) are not yet
implemented.

# One measurement of an independent, bench-mounted sensor (05B C05;
# grasping_control.experimental.outcome.observation). EXPERIMENTAL: only an
# outcome-confirmation monitor reads these; no controller, gateway or
# memory decision does. A simulated sensor publishes only the output of its
# declared sensor model, never simulator state.

builtin_interfaces/Time stamp   # when the quantity was measured (sensor clock)
string sensor_id                # bench sensor, e.g. bench/franka_hand/laser_bottom
uint64 sequence                 # per sensor, increasing
string quantity                 # what was measured, e.g. distance
string unit                     # SI unit of value and uncertainty, e.g. m
float64 value                   # NaN unless validity is "valid"
float64 uncertainty             # one standard deviation, same unit; NaN unless valid
string validity                 # valid, no_return, out_of_range, dropout or uncalibrated
string calibration_version      # the calibration the value was computed with
string provenance               # simulated:<model id> or hardware:<device id>

# ROS 2 packages

Source space of the colcon workspace rooted at `ros2_ws/`. Each subdirectory is
one ROS 2 package (`ament_cmake` for C++ components such as ros2_control
controllers and hardware interfaces, `ament_python` for Python nodes).

No packages exist yet; they are introduced from phase P02 onwards.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
COLCON_DEFAULTS_FILE=$PWD/colcon_defaults.yaml colcon build
colcon test && colcon test-result --verbose
```

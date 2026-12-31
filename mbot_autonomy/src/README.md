# Autonomy Source Guide

[Build and services](../README.md) · [System Guide](../../docs/SYSTEM.md)

| Directory | Entry points | Responsibility |
|---|---|---|
| [mbot](mbot/README.md) | diff_motion_controller.cpp, omni_motion_controller.cpp | Convert waypoints to body velocities |
| [slam](slam/README.md) | slam_main.cpp | Run the pose estimator and occupancy grid |
| [planning](planning/README.md) | exploration_main.cpp, motion_planner_server_main.cpp | Choose goals and generate paths |
| [utils](utils/) | geometric/pose_trace.cpp, timestamp.c, getopt.c | Interpolate pose history, read clocks and parse options |

Public headers follow the same layout under [include](../include/).
The [build configuration](../CMakeLists.txt) selects one motion controller per build.

# SLAM

[Autonomy](../../README.md) · [Source Guide](../README.md)

[slam_main.cpp](slam_main.cpp) handles mode requests and starts the worker
in [slam.cpp](slam.cpp). Follow one update through these files.

1. [moving_laser_scan.cpp](moving_laser_scan.cpp) interpolates the robot pose at each ray timestamp.
2. [action_model.cpp](action_model.cpp) samples a turn, a signed translation and a second turn from odometry.
3. [sensor_model.cpp](sensor_model.cpp) sums the scores of beam endpoints near occupied cells.
4. [particle_filter.cpp](particle_filter.cpp) normalizes weights and estimates position and heading.
5. [mapping.cpp](mapping.cpp) updates hit cells and traces each beam through the grid.

[occupancy_grid.cpp](occupancy_grid.cpp) converts between the grid, LCM
messages and saved maps. The [grid helpers](../../include/utils/grid_utils.hpp)
convert between cell coordinates and metres.

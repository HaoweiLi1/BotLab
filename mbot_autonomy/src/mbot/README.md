# Motion Control

[Autonomy](../../README.md) · [Source Guide](../README.md)

[Classic](diff_motion_controller.cpp) stores the path in reverse order so
the next target is at the back of the vector. A SLAM pose updates the transform
between odometry and the map at the measurement timestamp. Newer odometry
then gives a current pose in the same frame as the waypoints.

The carrot controller follows the active waypoint. At the final waypoint,
the turn controller aligns the robot with the requested heading.
[Omni](omni_motion_controller.cpp) can translate in both body axes and uses
a separate lookahead controller.

[drive_square.cpp](drive_square.cpp) shows how to publish a path. It sends
a live command as soon as the program starts.

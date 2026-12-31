# From a Lidar Scan to a Wheel Command

[BotLab](../README.md) · [Autonomy](../mbot_autonomy/README.md) · [Firmware](../mbot_firmware/README.md) · [Vision](../mbot_vision/README.md)

The competition robot used an RPLidar A1, wheel encoders, a BHI160B IMU
and a CSI camera. The Pi runs the navigation processes. The Pico runs the
motor loop on its own clock.

![MBot software components and the connections between the Pi and Pico](../media/Software.png)

The diagram includes the wider MBot software stack. The lidar driver,
LCM message definitions, time synchronization, serial bridge and web interface
are external to this repository.

## 1. Align the Scan with Odometry

The [SLAM worker](../mbot_autonomy/src/slam/slam.cpp) checks that odometry
covers the first ray, then requests a pose at the time of the last ray.
If the scan ends after the latest odometry sample,
[PoseTrace](../mbot_autonomy/src/utils/geometric/pose_trace.cpp) returns
that sample. [MovingLaserScan](../mbot_autonomy/src/slam/moving_laser_scan.cpp)
uses each ray’s timestamp to account for motion during the scan.

The [particle filter](../mbot_autonomy/src/slam/particle_filter.cpp) resamples
the previous distribution, applies a noisy odometry increment and scores the
resulting poses against the map. The heading estimate averages sine and cosine
so two directions near −π and π remain close.

![Particle propagation and scan matching in the occupancy grid](../media/SLAM.png)

The [mapping pass](../mbot_autonomy/src/slam/mapping.cpp) updates signed
log odds on a 20 m × 20 m grid with 2.5 cm cells. Positive values indicate
occupied space, negative values indicate free space and zero marks unknown
space. Localization on a saved map keeps that grid fixed.

## 2. Select a Frontier and Plan a Route

[Frontier detection](../mbot_autonomy/src/planning/frontiers.cpp) follows
connected free space from the robot and groups unknown cells along its edge.
A frontier lies in unknown space. The planner therefore searches for a nearby
goal with enough clearance for the robot.

[A*](../mbot_autonomy/src/planning/astar.cpp) considers eight neighboring cells
and adds a cost near obstacles. The resulting path keeps the start cell,
the turns and the requested goal pose. If the goal fails the clearance check,
the [planner](../mbot_autonomy/src/planning/motion_planner.cpp) returns
only the starting pose. During [exploration](../mbot_autonomy/src/planning/exploration.cpp),
the return target is the map origin.

![A planned path with turns through the mapped environment](../media/AstarPlanning.png)

## 3. Follow the Waypoints

The [Classic controller](../mbot_autonomy/src/mbot/diff_motion_controller.cpp)
aims at a point up to one metre ahead on the line to the active waypoint.
If the bearing error exceeds 60°, it turns in place. Intermediate waypoints
use an 8 cm tolerance on each axis. The final waypoint uses 5 cm, followed
by a turn to the requested heading.

![Linear and angular velocity recorded during path following](../media/Velocity.png)

## 4. Drive the Wheels

The [Pico loop](../mbot_firmware/src/mbot_classic.c) runs at 25 Hz.
For a body velocity command, it corrects yaw rate before computing the wheel
targets. Each wheel gets a feedforward duty from calibration and a feedback
correction from its measured speed. The loop limits the duty change to 0.05
per tick.

![Feedforward calibration and feedback in the Classic motor controller](../media/FirmwareControl.png)

## LCM Channels

| Channel | Producer | Consumer |
|---|---|---|
| `MBOT_TIMESYNC` | Host clock service | Motion controller and Pico |
| `MBOT_SYSTEM_RESET` | Mode selector | SLAM service |
| `MBOT_ODOMETRY_RESET` | SLAM or a path example | Pico through the serial bridge |
| `LIDAR` | Lidar driver | SLAM |
| `MBOT_ODOMETRY` | Pico through the serial bridge | SLAM and motion controller |
| `SLAM_POSE` | SLAM | Planner, controller and cone subscriber |
| `SLAM_MAP` | SLAM | Exploration and planning server |
| `PATH_REQUEST` | Web interface | Planning server |
| `CONTROLLER_PATH` | Exploration, planning server or a path example | Motion controller |
| `MSG_CONFIRM` | Classic motion controller | Exploration |
| `MBOT_MAX_VEL` | Exploration or path example | Classic motion controller |
| `MBOT_VEL_CMD` | Motion controller | Pico through the serial bridge |
| `MBOT_CONE_ARRAY`, `MBOT_APRILTAG_ARRAY` | Vision publisher | Vision subscriber |

The [channel definitions](../mbot_autonomy/include/mbot/mbot_channels.h)
and [serial callbacks](../mbot_firmware/src/mbot_comms.c) connect the two
processors. The [vision subscriber](../mbot_vision/tag_cone_lcm_subscriber.py)
records cone positions separately from the lidar map.

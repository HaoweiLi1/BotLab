<div align="center">

# BotLab

**Autonomous Mapping, Exploration and Navigation on the MBot Classic**

Haowei Li · Xinyu Xu · Jinjia Guo<br>
ROB 550 · Robotic Systems Laboratory · University of Michigan

[Project Report](Report.pdf) · [Quick Start](#quick-start) · [Competition](#competition-results) · [Experiments](#experimental-results) · [Architecture](#system-architecture) · [Development](#development)

[<img src="media/SpeedRun.gif" alt="The differential-drive MBot following the speed run course" width="88%">](Report.pdf)

*Speed Run · Two laps in 42 seconds*

</div>

## Overview

**BotLab** runs on a differential-drive MBot Classic. In the speed run, the
robot follows a fixed course for two laps. In the maze, it builds a map from
lidar scans and chooses where to go next as each passage comes into view.

For the final task, the team places the robot at an unknown location in the
maze. The robot matches new scans against its saved map, estimates its
position and heading, and plans a route back to the map origin.

## Quick Start

Explore the recorded runs with Python 3 and NumPy. This example reads two pose
files locally and sends no commands to a robot.

```bash
git clone --depth 1 https://github.com/HaoweiLi1/BotLab.git
cd BotLab/mbot_autonomy/python
python3 compare_RMS_error.py
```

The two [SLAM traces](mbot_autonomy/README.md#recorded-runs) share **182 timestamps**.
The script reports RMS differences of **0.321 m** in position and **1.332 rad**
in heading. The script compares two pose estimates and subtracts angles
directly across the ±π boundary. The [course report](Report.pdf#page=8) gives 0.17 m and
0.13 rad for the original experiment.

For a robot build, start with the [Pico firmware](mbot_firmware/README.md),
then set up [navigation](mbot_autonomy/README.md) on the Pi. The
[camera guide](mbot_vision/README.md) covers calibration and detection.

## Competition Results

Our team placed **first in its session** at the ROB 550 final competition.
[Section IV of the report](Report.pdf#page=8) describes both tasks.

| Task | Run | Reported result |
|---|---|---|
| Speed Run | Follow the designated route twice | 42 s, full marks, pose error within 3 cm and 5° |
| Maze Explorer | Explore the maze, relocalize after placement and return home | 500 points, final error below 3 cm and 5° |

<div align="center">

<img src="media/Exploration.gif" width="48%" alt="The MBot expanding its occupancy map as it explores the maze">
<img src="media/Relocalization.gif" width="48%" alt="A dispersed particle cloud converging on the robot pose in the saved map">

*Left · Frontier exploration &nbsp; / &nbsp; Right · Relocalization in a known map*

</div>

## Experimental Results

| Test | Reported observation | Source |
|---|---|---|
| Odometry | In a 360° turn, mean heading error fell from **0.80 rad to 0.02 rad** after combining encoder and IMU measurements. | [Table III](Report.pdf#page=6) |
| Relocalization | The filter started with **10,000 particles** spread across free space. Within a few seconds, they clustered around the robot’s pose. | [Fig. 9](Report.pdf#page=8) |

<div align="center">

[<img src="media/AstarPlanning.png" width="46%" alt="A planned route and the robot’s trajectory around a wall in the occupancy grid">](media/AstarPlanning.png)
[<img src="media/Velocity.png" width="50%" alt="Four peaks in yaw rate as forward speed drops at the corners of a square">](media/Velocity.png)

*Left · A\* route and recorded trajectory &nbsp; / &nbsp; Right · Velocity during a square run*

</div>

In the [planning test](Report.pdf#page=8), the planner removes intermediate
points on straight segments and keeps the turns around the wall. In the
[square run](Report.pdf#page=7), each peak in yaw rate (green) coincides
with a drop in forward speed (blue) as the robot reaches a corner.

## System Architecture

The **Raspberry Pi 4** runs navigation and vision. It sends velocity commands
over USB to the **Raspberry Pi Pico**, which controls the wheels at **25 Hz**
and returns odometry. The [system guide](docs/SYSTEM.md) traces a lidar scan
through this loop and lists the main LCM channels.

<div align="center">

[<img src="media/Software.png" width="78%" alt="MBot processes on the Pi exchange LCM messages with the lidar driver and the serial bridge to the Pico">](docs/SYSTEM.md)

*The wider MBot stack includes external drivers, a serial bridge and a web interface.*

</div>

| Stage | How it works |
|---|---|
| [Odometry](mbot_firmware/src/mbot_classic.c) | Encoders estimate forward speed and yaw rate. If the BHI160B gyro disagrees by more than 0.3°/s, its reading replaces the encoder yaw rate. |
| [SLAM](mbot_autonomy/src/slam/README.md) | A particle filter matches RPLidar A1 scans to a 20 m × 20 m occupancy grid with 2.5 cm cells. |
| [Exploration](mbot_autonomy/src/planning/frontiers.cpp) | The robot searches for a reachable goal near the boundary between free and unknown space. |
| [Planning](mbot_autonomy/src/planning/astar.cpp) | A* searches eight neighboring cells and adds a cost near obstacles. |
| [Path following](mbot_autonomy/src/mbot/diff_motion_controller.cpp) | The carrot controller aims up to 1 m ahead toward the next waypoint and turns in place for bearing errors above 60°. |
| [Motor control](mbot_firmware/src/mbot_controller.c) | A yaw rate correction adjusts wheel targets. Each motor combines calibrated feedforward with PID feedback. |
| [Vision](mbot_vision/README.md) | A CSI camera feeds cone and AprilTag detectors. Both publish detections independently of the lidar map. |

## Development

| Component | Start here | Hardware |
|---|---|---|
| [Firmware](mbot_firmware/README.md) | [Motor calibration](mbot_firmware/tests/mbot_calibrate_classic.c) · [Classic control loop](mbot_firmware/src/mbot_classic.c) | Raspberry Pi Pico, encoders and IMU |
| [Autonomy](mbot_autonomy/README.md) | [SLAM](mbot_autonomy/src/slam/slam.cpp) · [Exploration](mbot_autonomy/src/planning/exploration.cpp) · [Two-lap course](mbot_autonomy/python/send_path.py) | Raspberry Pi 4 with RPLidar A1 |
| [Vision](mbot_vision/README.md) | [Cone detector](mbot_vision/camera/cone_detector.py) · [AprilTag detector](mbot_vision/camera/apriltag_detector.py) | Raspberry Pi 4 with CSI camera |

The [SLAM service](mbot_autonomy/services/mbot-slam.service) starts with
200 particles. The 10,000-particle setting above was specific to the
relocalization test.

Each component retains its own license and credits.
See [firmware](mbot_firmware/LICENSE), [autonomy](mbot_autonomy/LICENSE)
and [vision](mbot_vision/LICENSE).

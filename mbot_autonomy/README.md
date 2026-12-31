# MBot Autonomy

[BotLab](../README.md) · [System Guide](../docs/SYSTEM.md) · [Firmware](../mbot_firmware/README.md) · [Vision](../mbot_vision/README.md)

The Raspberry Pi combines odometry and lidar scans into a pose and an occupancy
map. A planner turns a requested goal or a frontier into waypoints. The motion
controller follows those waypoints and sends body velocities to the Pico.

## Recorded Runs

From `mbot_autonomy/`, compare the saved poses with Python 3 and NumPy.

```bash
cd python
python3 compare_RMS_error.py
cd ..
```

The [comparison script](python/compare_RMS_error.py) pairs
[534 estimates](python/slam_pose_log_messages.txt) with
[529 estimates](python/slam_pose_messages.txt) by exact timestamp. It finds
182 matches. The separate [ground-truth recording](python/ground_truth_log_messages.txt)
has no exact timestamp matches with either trace.

| Recording | Available measurements |
|---|---|
| [Maze](python/maze.log) | 321 lidar scans, 321 SLAM poses, 65 maps, odometry and motor data |
| [Full rays](python/drive_maze_full_rays.log) | 529 SLAM poses |
| [Square 1](python/drive_square_1.log) | Body velocity |
| [Square 4](python/drive_square_4.log) | Wheel odometry |

The original [log reader](python/plot_log.py) appends to
`slam_pose_log_messages.txt`. Its bundled example decoder differs from the
pose type in these recordings. The comparison above uses the existing text
files directly.

## Build

Use a Linux environment with CMake, a C++14 compiler, GTK 2 development
headers, Boost headers, LCM and the generated MBot messages from
[mbot_lcm_base](https://github.com/mbot-project/mbot_lcm_base).
Run the following commands from `mbot_autonomy/`.

```bash
cmake -S . -B build -DMBOT_TYPE=DIFF
cmake --build build
```

Use `DIFF` for the Classic and `OMNI` for the three-wheel robot. The
[CMake configuration](CMakeLists.txt) defaults to `OMNI` when the option is omitted.

| Binary in `build/` | Purpose |
|---|---|
| `mbot_slam` | Estimate pose, build a map or localize on a saved map |
| `mbot_motion_controller` | Follow `CONTROLLER_PATH` and publish `MBOT_VEL_CMD` |
| `motion_planning_server` | Respond to goal requests from the web interface |
| `exploration` | Visit frontiers and plan a return to the origin |
| `drive_square` | Send a one-metre square path, with four laps by default |
| `astar_test` | Time searches on the course maps in `../../mbot_example_logs/astar/` relative to the working directory |

With `--use-gui`, [astar_test](src/planning/astar_test.cpp) publishes maps and
paths on the live `SLAM_MAP` and `CONTROLLER_PATH` channels.

## Robot Services

The [installer](scripts/install.sh) builds the code, installs the SLAM and motion
controller binaries and copies both service files. It uses `sudo`. The
`--no-enable` option skips enabling and restarting the services.

```bash
./scripts/install.sh -t DIFF --no-enable
systemctl status mbot-slam.service mbot-motion-controller.service
```

On the robot, enable the services when the lidar driver, time synchronization
and serial bridge are ready.

```bash
sudo systemctl enable --now mbot-slam.service mbot-motion-controller.service
```

The [SLAM service](services/mbot-slam.service) starts in listening mode
with 200 particles and `/home/mbot/current.map`. It waits for a mode request
on `MBOT_SYSTEM_RESET`. For standalone use, run one SLAM instance at a time.

| SLAM option | Input and behavior |
|---|---|
| `--map FILE` | Full SLAM writes the occupancy map to this path |
| `--localization-only --map FILE` | Use a saved map for scan matching |
| `--random-initial-pos` | Sample initial particles from free cells on a known map |
| `--mapping-only` | Build the map from an external `SLAM_POSE` stream |
| `--action-only --map FILE` | Load a map, propagate particles from odometry and publish odometry as `SLAM_POSE` without scoring scans |

**Motion examples send live commands.** [send_path.py](python/send_path.py)
resets odometry, sets the speed limits and submits the two-lap course.
[drive_square.cpp](src/mbot/drive_square.cpp) publishes a separate square route.

## Source Guide

Start with [motion control](src/mbot/README.md), [SLAM](src/slam/README.md)
or [planning](src/planning/README.md). The [source index](src/README.md) connects
the executables to their entry points. See the [component license](LICENSE).

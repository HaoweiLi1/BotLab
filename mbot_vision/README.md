# MBot Vision

[BotLab](../README.md) · [System Guide](../docs/SYSTEM.md) · [Autonomy](../mbot_autonomy/README.md)

The CSI camera provides two measurements. A YOLO detector estimates cone
positions from their image height. An AprilTag detector estimates the pose
of each square tag from its four corners. Both feed the annotated video
stream and the LCM publisher.

## Recorded Cone Positions

The [sample file](cone_info.txt) contains the last position estimates
for the red, green and blue cones. From `mbot_vision/`, run the following
command with Python 3 and Matplotlib to regenerate the plot in `media/`.

```bash
python3 draw_cone_position.py
```

![Recorded positions of the red, green and blue cones](media/cone_positions.png)

## Camera Setup

Run the camera programs from `mbot_vision/` on the Pi. They read calibration,
model and image files relative to the working directory.

| Component | Dependencies |
|---|---|
| Preview and capture | Picamera2, libcamera, OpenCV, NumPy and Flask |
| Detection | Ultralytics, NCNN and the AprilTag binding that provides `from apriltag import apriltag` |
| Messaging | LCM and the generated `mbot_lcm_msgs` Python package |

With the MBot camera stack and message bindings available, install the model
runtime in the active Python environment and start the preview.

```bash
python3 -m pip install ultralytics ncnn
python3 video_streamer.py
```

Open `http://<mbot-ip>:5001/` on the robot network. Stop the preview before
starting another camera program. The preview, image capture page and annotated
viewer share the camera and port.

### Calibration

1. Check the resolution and frame rate in [config.py](utils/config.py).
   The default is 1280 × 720 at 20 fps. The [camera driver](camera/camera.py)
   flips both axes for the mounting orientation.
2. Run `python3 save_image.py` and open the capture page. Save several
   views of the checkerboard, varying the angle and position. Image numbering
   restarts at one each time the program starts.
3. Stop the capture page. Match the inner corner counts and square spacing
   in [camera_calibration.py](camera_calibration.py) to the board. The
   defaults are 6 × 8 corners and 25 mm spacing.
4. Run `python3 camera_calibration.py`. It reads `images/*.jpg` and saves
   the camera matrix and distortion coefficients in `cam_calibration_data.npz`.

## Detection

Run `python3 tag_cone_detection.py` to view both detectors on the stream.
Each detector processes every fifth frame by default and keeps the most recent
detections between updates.

| Detector | Scale | Output |
|---|---|---|
| [Cones](camera/cone_detector.py) | 80 mm cone height | Lateral X and depth Z in millimetres |
| [AprilTags](camera/apriltag_detector.py) | 54 mm for IDs below 10, 10.8 mm otherwise | Translation in millimetres, Euler angles in degrees and a WXYZ quaternion |

The [NCNN model](utils/best_ncnn_model/metadata.yaml) recognizes blue, green,
pink, red and yellow cones.
The [training notebook](utils/cone_detection_train.ipynb) and
[NCNN exporter](utils/ncnn_model_converter.py) are in `utils/`. The exporter
reads `best.pt` from its working directory.

## LCM Messages

Stop the viewer and start `python3 tag_cone_lcm_publisher.py`. The
[publisher](tag_cone_lcm_publisher.py) sends the latest arrays on every frame.
Cone confidence must be strictly above 0.8 with the default settings.

**Starting the subscriber overwrites `cone_info.txt`.** Preserve the sample
first if needed, then run `python3 tag_cone_lcm_subscriber.py` in another terminal.

| Channel | [Subscriber](tag_cone_lcm_subscriber.py) behavior |
|---|---|
| `SLAM_POSE` | Update the robot position and heading |
| `MBOT_CONE_ARRAY` | Write the latest position estimate for each cone color |
| `MBOT_APRILTAG_ARRAY` | Decode tag poses separately from the cone map |

[explore_cones.py](explore_cones.py) is an unfinished path example.
The original vision examples credit Shaw Sun as maintainer.
See the [component license](LICENSE).

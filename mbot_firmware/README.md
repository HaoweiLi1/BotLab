# MBot Firmware

[BotLab](../README.md) · [System Guide](../docs/SYSTEM.md) · [Autonomy](../mbot_autonomy/README.md)

The Raspberry Pi Pico samples the encoders and IMU, integrates odometry
and drives the motors at 25 Hz. The competition robot uses the **Classic**
differential drive. The **Omni** configuration has three wheels.

## Build

Start in `mbot_firmware/` with CMake 3.13 or newer and an Arm bare-metal
toolchain. The [build](CMakeLists.txt) expects the MBot Pico SDK with TinyUSB
in `lib/pico-sdk/` and the serial message header `mbot_lcm_msgs_serial.h`
on the include path, typically in `/usr/local/include/`.

The original [setup script](setup.sh) assumes a standalone firmware checkout
with its own Git metadata and SDK submodule. This combined repository keeps
the [submodule description](.gitmodules) but does not contain the SDK checkout.
Use an MBot workspace with those dependencies in place.

```bash
cmake -S . -B build -DMBOT_TYPE=CLASSIC
cmake --build build
```

| Option | [Classic](include/config/mbot_classic_config.h) | [Omni](include/config/mbot_omni_config.h) |
|---|---|---|
| `MBOT_TYPE` | `CLASSIC` (default) | `OMNI` |
| `ENC` | 20, 40 or 48 | 20 or 48 |
| `OMNI_WHEEL_DIAMETER` | Unused | 96 or 101 mm |

The default Classic image is `mbot_classic_v1.1.0.uf2`. Explicit hardware
options add suffixes to the filename. The [release script](build_all.sh)
clears `build/` before starting the seven configurations.

## Calibration

Choose the calibration and operating images for the same drive and encoder
configuration. **The calibration image starts the motors on boot** and writes
the fitted parameters to FRAM. The MBot OS image
on the Pi provides `mbot-upload-firmware`.

For the default Classic configuration, flash the calibration image first.

```bash
sudo mbot-upload-firmware flash build/mbot_calibrate_classic_v1.1.0.uf2
```

Wait for calibration to finish, then flash the operating image.

```bash
sudo mbot-upload-firmware flash build/mbot_classic_v1.1.0.uf2
```

The [Classic calibration](tests/mbot_calibrate_classic.c) and
[Omni calibration](tests/mbot_calibrate_omni.c) use different wheel layouts.
See the original setup guides for [Classic](https://rob550-docs.github.io/docs/botlab/setup-guide/mbot-system-setup.html)
and [Omni](https://hellorob.org/mbot/).

## Control Loop

| Source | Role |
|---|---|
| [mbot_classic.c](src/mbot_classic.c) | Compare encoder and gyro yaw rates and limit the change in motor duty |
| [mbot_controller.c](src/mbot_controller.c) | Apply yaw and wheel feedback for Classic body velocity commands |
| [mbot_omni.c](src/mbot_omni.c) | Convert body motion into three wheel targets using open-loop calibration |
| [mbot_odometry.c](src/mbot_odometry.c) | Rotate body velocity into the odometry frame and integrate pose |
| [mbot_comms.c](src/mbot_comms.c) | Register serial topics and handle clock, reset and velocity messages |

The [one-second timeout](mbot/include/mbot/defs/mbot_params.h) measures time
since the last host clock update. The [Python motion example](python/mbot_move_simple.py)
resets odometry, commands a turn at 3.3 rad/s, waits five seconds and then
publishes zero velocity.

The original firmware credits Dr. Peter Gaskell and Shaw Sun as maintainers.
See the [firmware license](LICENSE) and [RC library license](rc/LICENSE).

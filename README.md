# Minibot

[![Firmware](https://github.com/grupo-avispa/minibot/actions/workflows/firmware.yml/badge.svg)](https://github.com/grupo-avispa/minibot/actions/workflows/firmware.yml)
[![Docker](https://github.com/grupo-avispa/minibot/actions/workflows/docker.yml/badge.svg)](https://github.com/grupo-avispa/minibot/actions/workflows/docker.yml)
[![License: CC BY-NC-SA 4.0](https://img.shields.io/badge/License-CC%20BY--NC--SA%204.0-lightgrey.svg)](LICENSE)
[![PlatformIO](https://img.shields.io/badge/built%20with-PlatformIO-orange.svg?logo=platformio&logoColor=white)](https://platformio.org/)
[![ROS 2 Lyrical](https://img.shields.io/badge/ROS%202-Lyrical-22314E.svg?logo=ros&logoColor=white)](https://docs.ros.org/)
[![micro-ROS](https://img.shields.io/badge/micro--ROS-WiFi-blue.svg)](https://micro.ros.org/)
[![ESP32-S3](https://img.shields.io/badge/ESP32--S3-ESP--IDF-E7352C.svg?logo=espressif&logoColor=white)](firmware/)

An open, low-cost **differential-drive autonomous robot** built around the **ESP32-S3** and **micro-ROS**, designed as a teaching platform for **ROS 2**. The firmware streams LiDAR scans, IMU data, and wheel odometry to a ROS 2 host over WiFi and drives the robot from `cmd_vel` commands, so students can experiment with the full SLAM → localization → navigation stack (SLAM Toolbox + Nav2) on real hardware.

Developed by the **AVISPA** research group, Department of Electronic Technology, University of Málaga.

![Minibot](docs/robot.png)

## Features

- **micro-ROS over WiFi** — the ESP32-S3 registers as a ROS 2 node through a micro-ROS Agent that it finds by discovery, no USB tether required.
- **WiFi portal** — at power on the robot opens its own network for one minute and a captive portal lets you choose the WiFi it has to join, so the credentials are not in the code.
- **Over-the-air update** — new firmware is flashed through WiFi, with two application slots and automatic rollback ([firmware/docs/ota.md](firmware/docs/ota.md)).
- **Differential drive** with two JGA25-371 DC gearmotors, quadrature encoders and a **PID velocity loop** per wheel, driven by `/cmd_vel` (`geometry_msgs/TwistStamped`). The robot stops if the commands stop arriving.
- **Odometry and IMU** — wheel odometry on `/odom`, a BMI160 IMU on `/imu/data_raw` (gyroscope bias measured at start) and an EKF in `minibot_nav` that fuses both on `/odom/corrected`.
- **2D LiDAR** — a 3irobotix Delta-2A parsed on-device and published as one `sensor_msgs/LaserScan` of 384 samples per revolution, already turned so its 0 degrees point to the front of the robot.
- **FreeRTOS multitasking** — the LiDAR serial port (core 0) and the micro-ROS node (core 1) run in their own tasks, next to the WiFi manager.
- **3D-printable chassis** — Fusion 360 source, STEP, and ready-to-print STL files, plus a custom KiCad PCB.

## Repository layout

| Path                      | Description                                                                                  |
| ------------------------- | -------------------------------------------------------------------------------------------- |
| [firmware/](firmware)         | micro-ROS firmware for the ESP32-S3 (ESP-IDF with PlatformIO): motors, encoders, IMU, LiDAR, WiFi portal and over-the-air update. |
| [ros/](ros)             | ROS 2 side: `minibot_description` (URDF/xacro), `minibot_nav` (SLAM Toolbox + Nav2) and a Docker image with a Compose file to run them. |
| [designs/](designs)       | Mechanical design: Fusion 360 (`.f3z`), STEP, and printable STLs.                            |
| [schematics/](schematics) | KiCad project for the control PCB (schematic, layout, gerbers, 3D STEP).                     |
| [datasheets/](datasheets) | Component datasheets (ESP32, JGA25-371, DRV8871, BMI160, LM2596S).                           |
| [docs/](docs)             | Images and documentation assets.                                                            |

### Firmware modules — [firmware/](firmware)

| Module                                                      | Responsibility                                                                 |
| ----------------------------------------------------------- | ------------------------------------------------------------------------------ |
| [lib/motors](firmware/lib/motors)                           | `BdcMotor` (MCPWM driver, quadrature decoder and PID per wheel) and `DiffBase` (velocity commands to wheel speeds, odometry). |
| [lib/imu](firmware/lib/imu)                                 | `Bmi160` driver over I²C, with the start sequence and the gyroscope bias.      |
| [lib/lidar](firmware/lib/lidar)                             | `XiaomiLidar` (serial reading and speed control of the Delta-2A), frame parser and `ScanAssembler`. |
| [lib/wifi](firmware/lib/wifi)                               | `WifiManager`: temporary access point, stored credentials and mDNS name.       |
| [lib/web](firmware/lib/web)                                 | `WebServer` (portal, update and `/info`) and `DnsServer` of the captive portal. |
| [main/ros_node.cpp](firmware/main/ros_node.cpp)             | micro-ROS entities, time sync, reconnection and the publishers and subscription. |
| [main/main.cpp](firmware/main/main.cpp)                     | Builds the configuration, starts the devices and the micro-ROS task.           |

## Hardware

- **MCU board:** ESP32-S3-DevKitC-1 (16 MB flash), PlatformIO board `esp32-s3-devkitc-1`
- **Motors:** 2× JGA25-371 DC gearmotors with quadrature encoders
- **Motor driver:** DRV8871 H-bridge (per motor), 2-pin PWM control
- **LiDAR:** 3irobotix Delta-2A 2D scanner (≈0.13–8 m), UART TTL 3.3 V
- **IMU:** Bosch BMI160 6-axis (I²C)
- **Power:** 3S Li-Ion 18650 pack with BMS (≈11.1 V) → 12 V to motors; LM2596S buck converter → 5 V rail for the board and the LiDAR
- **Chassis & PCB:** 3D-printed body (PLA + TPU, see [designs/](designs)) on a custom KiCad PCB (see [schematics/](schematics)). The OLED displays, RGB LED and audio module of the PCB are not driven by this firmware.

Datasheets for the main components are in [datasheets/](datasheets).

### Pinout (ESP32-S3 GPIO)

| Subsystem        | Signal                           | GPIO     |
| ---------------- | -------------------------------- | -------- |
| Left motor       | PWM A / B                        | 6 / 7    |
| Left encoder     | A / B                            | 15 / 16  |
| Right motor      | PWM A / B                        | 11 / 12  |
| Right encoder    | A / B                            | 13 / 14  |
| LiDAR            | UART RX (UART 2) / motor PWM     | 18 / 17  |
| IMU (I²C)        | SDA / SCL                        | 9 / 10   |

The pins are `constexpr` values in [firmware/include/config_robot.hpp](firmware/include/config_robot.hpp), [config_lidar.hpp](firmware/include/config_lidar.hpp) and [config_imu.hpp](firmware/include/config_imu.hpp). The IMU answers at the I²C address `0x68` (SDO to GND), set in `config_imu.hpp`.

### Robot constants

- Wheel radius: `0.043 m`
- Distance between the wheels (track width): `0.220 m`
- Encoder ticks per wheel revolution: `12000`
- Speed range: `0.01 – 0.3 m/s`
- PID gains (per wheel): `kp = 0.8`, `ki = 0.4`, `kd = 0.1`
- Direction of the front of the robot in the frame of the LiDAR: `106°` (`LIDAR_FRONT_ANGLE_DEG`)

All of them are in [firmware/include/config_robot.hpp](firmware/include/config_robot.hpp) and [config_lidar.hpp](firmware/include/config_lidar.hpp).

## Requirements

- [PlatformIO](https://platformio.org/) (CLI or the VS Code extension), `git`, `python3` and `curl`
- The repository cloned with its submodule (`git clone --recurse-submodules`): the micro-ROS component is a git submodule under `firmware/components/`
- A **micro-ROS Agent** on the host, which the Docker Compose files of [ros/](ros) and [firmware/](firmware) start without a local ROS 2 install
- A ROS 2 installation on the host only for RViz and the teleop

## Configuration

Nothing needs to be edited to connect the robot. At power on it opens the network `Minibot-XXXX` (the last bytes of its MAC address) for one minute: join it with a phone, the portal opens by itself (or browse to `http://192.168.4.1`), pick your WiFi, write its password and press **Connect**. The credentials are stored in the flash and used at every start. The robot also answers to its host name, the name of its network in lower case (for example `minibot-1219.local`).

The micro-ROS Agent is found by multicast discovery on the port `7400`, so you do not need its IP. `AGENT_IP` and `AGENT_PORT` in [firmware/include/config_transport.hpp](firmware/include/config_transport.hpp) are only a fallback, and the ROS domain, names and periods are in [firmware/include/config_ros.hpp](firmware/include/config_ros.hpp) (the domain is `42`).

Pins, mechanics, PID gains and LiDAR settings are `constexpr` values in `firmware/include/config_*.hpp` (see [firmware/README.md](firmware/README.md#configuration) for the whole list).

## Build, flash and monitor

[firmware/](firmware) is a PlatformIO project. The first build compiles micro-ROS from source and takes several minutes; see [firmware/README.md](firmware/README.md) for the setup. From that directory:

```bash
cd firmware

./build.sh run                           # compile
./build.sh run -t upload                 # flash over USB (the first time)
./build.sh run -e esp32-s3-ota -t upload # flash through WiFi once the robot is in your network
./build.sh run -t monitor                # open the serial monitor
```

`build.sh` runs `pio` without the ROS 2 environment of your shell, which would break the build; with no ROS 2 sourced, `pio run` works as well. The over-the-air update, its password and the update of several robots are in [firmware/docs/ota.md](firmware/docs/ota.md).

## Running with ROS 2

1. Start the micro-ROS Agent on your host, with discovery enabled so the robot finds it:

   ```bash
   cd firmware
   docker compose up udp-agent
   ```

   or, with ROS 2 installed, `ros2 run micro_ros_agent micro_ros_agent udp4 --port 9999 --discovery 7400`. The Compose file of [ros/](ros) starts the same Agent together with SLAM or navigation.

2. Power on the robot. It joins the stored WiFi, finds the Agent, registers its node and synchronizes its clock with the host. If the Agent becomes unreachable it stops the motors and creates its ROS entities again when the Agent is back.
3. Inspect the graph, using the same `ROS_DOMAIN_ID` as the robot (`42`):

   ```bash
   export ROS_DOMAIN_ID=42
   ros2 topic list
   ros2 topic echo /scan
   ```

### SLAM and navigation (Docker)

The [ros/](ros) folder holds the ROS 2 packages of the robot (`minibot_description`, `minibot_nav`) and a small runtime image (ROS 2 Lyrical, SLAM Toolbox and Nav2, no development packages). The Compose file also starts the micro-ROS Agent, so no local ROS 2 install is needed. The image is built by GitHub Actions and published to `ghcr.io/grupo-avispa/minibot`; `docker compose pull` downloads it, `docker compose build` builds it locally:

```bash
cd ros
cp .env.example .env                    # ROS_DOMAIN_ID (42), agent port (9999) and map
docker compose up slam                  # agent + description + SLAM: make a map
docker compose exec slam ros2 run nav2_map_server map_saver_cli -f /maps/map
docker compose up nav                   # agent + description + Nav2 on ros/maps/$MAP
```

Maps are stored in `ros/maps`. In navigation, AMCL starts at the origin of the map: give the real pose of the robot with **2D Pose Estimate** in RViz. RViz is not in the image: run it on the host (see [below](#mapping-with-keyboard-teleop-and-rviz)).

### Mapping with keyboard teleop and RViz

To build a map, drive the robot around with the keyboard while SLAM Toolbox builds the map and RViz shows it. You need three terminals and a ROS 2 installation on the host (for RViz and the teleop); the SLAM stack itself runs in Docker. All of them must use the same `ROS_DOMAIN_ID` as `ros/.env` (and the robot, `42` by default).

1. **Start SLAM** (micro-ROS Agent, robot description and SLAM Toolbox) and power on the robot:

   ```bash
   cd ros
   docker compose up slam
   ```

   Check that the robot has connected: the agent log shows its session and `ros2 topic list` shows `/scan`, `/odom` and `/tf`.

2. **Open RViz** with the Minibot configuration (fixed frame `map`):

   ```bash
   ros2 launch minibot_nav rviz.launch.py
   ```

   `minibot_nav` has to be built in your host workspace. If you prefer not to, `rviz2 -d ros/minibot_nav/rviz/nav.rviz` loads the same configuration. You should see the robot model, the LiDAR points and the `/map` growing while the robot moves. The costmap, plan and particle displays stay empty in this mode: they only show data in navigation.

3. **Drive with the keyboard**:

   ```bash
   sudo apt install ros-$ROS_DISTRO-teleop-twist-keyboard    # once
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
   ```

   The firmware listens to `geometry_msgs/TwistStamped`, so the teleop has to publish it (`stamped:=true`, a version of `teleop_twist_keyboard` with that parameter is needed). Keep this terminal focused. The main keys are:

   | Key | Action |
   | --- | ------ |
   | `i` / `,` | forward / backward |
   | `j` / `l` | rotate left / right |
   | `u` `o` `m` `.` | forward and backward while turning |
   | `k` or space | stop |
   | `x` / `c` | decrease the linear / angular speed by 10 % |

   The robot moves at 0.2 m/s at most, so lower the speeds before driving. Move slowly and rotate gently (fast turns blur the scan matching), go through the whole room and come back to the starting point to close the loop.

4. **Save the map** from a fourth terminal when RViz shows it complete, before stopping SLAM:

   ```bash
   cd ros
   docker compose exec slam ros2 run nav2_map_server map_saver_cli -f /maps/map
   ```

   It creates `ros/maps/map.yaml` and `ros/maps/map.pgm`. Stop SLAM with `Ctrl+C` and run `docker compose up nav` to navigate on it (`MAP` in `ros/.env` selects another file).

### Topics and frames

Node: `minibot`, in the ROS domain `42`.

| Direction | Topic            | Type                         |
| --------- | ---------------- | ---------------------------- |
| Publish   | `/scan`          | `sensor_msgs/LaserScan`      |
| Publish   | `/odom`          | `nav_msgs/Odometry`          |
| Publish   | `/imu/data_raw`  | `sensor_msgs/Imu`            |
| Publish   | `/tf`            | `tf2_msgs/TFMessage`         |
| Subscribe | `/cmd_vel`       | `geometry_msgs/TwistStamped` |

`/odom/corrected` is not published by the robot: it is the output of the EKF of `minibot_nav`, which runs on the host.

Frames: the firmware publishes `odom` → `base_link`; `minibot_description` publishes the rest, including `laser_link` (the frame of `/scan`, with the orientation of `base_link`) and `imu_link`.

Drive the robot with, for example, the teleop of the [mapping guide](#mapping-with-keyboard-teleop-and-rviz). Without commands for 0.5 s the robot stops.

## Mechanical design

3D models live in [designs/](designs):

- `Fusion/Robotito v3.f3z` — editable Fusion 360 source
- `STEP/Robotito v3.step` — neutral CAD exchange format
- `STLs/` — printable parts (main body, wheels and tires, caster wheel + support, motor clamps, LiDAR support, PCB support and spacers, front face)

The control PCB (KiCad project, gerbers, and a 3D STEP export) is in [schematics/](schematics).

## Implementation notes

- The firmware runs a task for the LiDAR serial port (it assembles every revolution, so a slow network never makes it lose part of a scan), another for the micro-ROS node (they run on core 0 and core 1) and one for the WiFi manager.
- Motor speed is closed-loop: the quadrature counts feed a per-wheel PID, and odometry is integrated from them and published with the `odom` → `base_link` TF.
- The Delta-2A driver places every sample of a frame by its angle (16 frames of 24 samples per revolution), mirrors them to the ROS convention and turns the scan so its 0 degrees point to the front of the robot.
- At start the IMU measures the bias of the gyroscope with the robot still. The EKF of `minibot_nav` fuses the wheel speeds with the yaw rate of the gyroscope.
- A periodic sync aligns the clock of the robot with the micro-ROS Agent, so the timestamps are valid on the host. The TF carries the instant of the measurement and the scan the instant of the start of its revolution.
- The robot stops if it does not receive `/cmd_vel` for 0.5 s, and if the Agent is lost.

## License

This project — firmware, mechanical designs, schematics, and documentation — is licensed under the **Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License (CC BY-NC-SA 4.0)**.

You are free to **share** and **adapt** the material for **non-commercial** purposes, provided you give appropriate **credit** and license your derivatives under the **same** terms. Commercial use requires prior written permission from the author.

See [LICENSE](LICENSE) for the full text · [License summary](https://creativecommons.org/licenses/by-nc-sa/4.0/)

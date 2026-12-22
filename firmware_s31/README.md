# firmware_s31: the Minibot with the micronav navigation library, on an ESP32-S31

The Minibot's own sensors and motors on a board that navigates: the robot's drivers read the Delta-2A laser and the wheel encoders and hand every scan and every odometry step to the [micronav](https://github.com/grupo-avispa/micronav) library (`feed_scan()`, `feed_odometry()`); the library localizes (AMCL), plans and follows the path, and the velocity it asks for goes to the motors. micro-ROS over Wi-Fi shows the robot on the PC (RViz) and takes its missions (`navigate_to_pose`, "2D Goal Pose").

It lives next to the Arduino firmware ([`../firmware`](../firmware), PlatformIO, ESP32 DevKit C), which it does not touch: that one streams the sensors to a PC that navigates; this one navigates on the board. The S31 is needed because the map of a lab does not fit in the RAM of a classic ESP32 (the board has 16 MB of PSRAM), and it is built with native ESP-IDF v6.1, not PlatformIO.

> **Status.** The firmware **compiles** (1.38 MB of its 2 MB partition, no warning from this code) and the logic of the drivers is tested on a PC (32 tests). **Nothing of it has run on a robot**: not the UART, the pulse counters or the PWM, and the pins are not assigned. The same navigation and micro-ROS code, taking `/scan` and `/odom` from Gazebo instead of these drivers (micronav's `examples/ros_robot_s31`), ran on the board for 30 minutes. Expect to debug the first bring-up, in the order of [the checks](#bring-up-checks-in-order).

## What is here

| Path | What it is |
| --- | --- |
| `components/minibot_drivers/` | the logic of the drivers, with no hardware in it and tested on a PC: `Delta2AParser` (the bytes of the laser's UART to one scan per revolution), `WheelOdometry` (two encoder counts to a pose and a velocity), `WheelController` (a velocity to the duty of two motors, with feed-forward and a PI loop) |
| `main/real_robot.*` | the hardware: a task that reads the laser's UART, a task that reads the pulse counters and drives the PWM of the two H-bridges. It only moves bytes and numbers to and from `minibot_drivers` and the library |
| `main/robot_state_module.*`, `sensor_tap.*` | what the robot senses, published to the PC for RViz: `/scan` and `odom→base_link`, `base_link→laser_link` |
| `main/main.cpp` | the app: the map from the flash, the library, micro-ROS with reconnection |
| `include/config_minibot.hpp` | every constant: pins, geometry, signs, gains, map, frames, tasks |
| `test/` | the tests of `minibot_drivers` on a PC |

What is not here: the IMU (BMI160), the OLED eyes, the LED and the DFPlayer. micronav accepts IMU samples (`feed_imu()`) but does not need them, and this firmware does not read the BMI160 yet: the odometry is the wheels' alone.

## What you need

- **micronav** cloned next to this repository (`../../micronav` from this folder), or its path in the environment variable `MICRONAV_DIR`. The library, its ESP-IDF component and what is shared by the S31 firmwares (micro-ROS for the S31, `microros/esp32s31/`) come from there; nothing of it is copied here.
- **ESP-IDF v6.1** (the S31 is a *preview* target), in a shell with **no ROS 2 sourced** (the ROS variables break the build of micro-ROS). If every shell of yours sources ROS 2 and another ESP-IDF: `env -i HOME=$HOME PATH=/usr/bin:/bin TERM=$TERM bash --noprofile --norc`, then `export IDF_PATH=<esp-idf-v6.1>` and `. $IDF_PATH/export.sh`.
- **On the PC:** ROS 2, a micro-ROS agent on UDP (any port; yours is on 9999 in domain 0) and micronav's `examples/minibot_sim/ros/pc_tools.launch.py` (the map server and RViz).
- A **map** of the place, as a `map_server` map (`map.yaml` + `map.pgm`).

## Once

```bash
# 1. The map, into storage/ (not tracked). From the micronav repository:
../../micronav/examples/prepare_map.sh <dir with map.yaml and map.pgm> lab1310 storage
# 2. micro-ROS, patched for the S31 (the clean ESP-IDF shell):
tools/setup_microros.sh
# 3. Your Wi-Fi and the agent (not tracked):
cp ros_local.defaults.example ros_local.defaults
$EDITOR ros_local.defaults       # SSID, password, the PC's IP on that network, the agent's port
# 4. The pins: config_minibot.hpp, MINIBOT_PINS (below).
```

The map's name is `MINIBOT_MAP_NAME` in `config_minibot.hpp` (`lab1310`); the robot's start is `MINIBOT_START_*`: put the robot there, or set `MINIBOT_SET_START_POSE` to `false` and give its pose from RViz ("2D Pose Estimate").

**The pins.** The Minibot's PCB was made for an ESP32 DevKit C, whose GPIO numbers are not the S31's, so `MINIBOT_PINS` is all `-1` and **the board refuses to start the robot while any pin is -1**. Fill in the ten numbers of the S31 pins that you wired:

| Signal | Field | The DevKit C pin of the PCB (for reference) |
| --- | --- | --- |
| left motor, IN1 / IN2 (PWM) | `left_in1`, `left_in2` | 21 / 19 |
| left encoder A / B | `left_enc_a`, `left_enc_b` | 32 / 33 |
| right motor, IN1 / IN2 | `right_in1`, `right_in2` | 4 / 27 |
| right encoder A / B | `right_enc_a`, `right_enc_b` | 34 / 35 |
| laser UART RX / motor enable | `lidar_rx`, `lidar_motor_enable` | 26 / 25 |

The geometry is also in that header: the wheel radius and the track (from the Arduino firmware: 0.0427 m and 0.2195 m; the CAD says 0.0431 and 0.214), 1980 counts per turn, the sign of each encoder and of each motor, the speed limits (0.3 m/s, 2 rad/s) and the gains of the wheel control.

## Build, flash, run

```bash
cd firmware_s31
tools/idf.sh build                              # the first build compiles micro-ROS: about fifteen minutes
tools/idf.sh -p /dev/ttyACM0 flash monitor      # your serial port; Ctrl+] leaves the monitor
```

On the PC (ROS 2 sourced, the agent running), the map and RViz, **without** `use_sim_time`:

```bash
ros2 launch <micronav>/examples/minibot_sim/ros/pc_tools.launch.py
```

The monitor says, in order: the map (`map lab1310: …`), `robot: laser on UART1 at 115200 baud, encoders and motors up`, `Wi-Fi up, address …`, `connected to the agent at <ip>:<port>: node 'micronav_s31' with the modules 'nav2' and …`, and every 10 s the localization, the mission state, the free memory and `laser: N revolutions, M frames (K bad) | encoders: counts L, R`. The Wi-Fi component prints the network's password in the log: delete that line before you share it.

Missions come from RViz ("2D Goal Pose") or from micronav's `examples/minibot_sim/ros/send_route.py`. Never run `micronav_ros2` or Nav2 at the same time as the board: two publishers of `map→odom` corrupt the transforms.

### Bring-up checks, in order

Do not try a mission until the previous check passes. Each needs only the monitor and your hands; take the wheels off the ground for the last ones.

| # | Check | What you should see | If not |
| --- | --- | --- | --- |
| 1 | The board starts the robot | `laser on UART1 …`; without it `a pin of MINIBOT_PINS … is -1` or the driver's error | assign the pins; the error names the driver that refused |
| 2 | The laser | the motor spins; `revolutions` grows steadily (a few per second) and `frames_ok` grows with `bad` near 0 | `frames_ok` stuck at 0: wrong RX pin, 3.3 V logic missing, wrong baud (`MINIBOT_LIDAR_BAUD`), or enable-pin polarity (`MINIBOT_LIDAR_ENABLE_ACTIVE_HIGH`). Many `bad`: noise on the line |
| 3 | The scan on the PC | `/scan` in RViz on the map's walls, **at the right angle**: if the scan's walls are turned, the laser's yaw (`MINIBOT_LASER_YAW`, 1.16 rad) or the scan's direction (`Delta2AConfig::reverse_order`) is wrong. A wrong yaw makes the localization impossible | |
| 4 | The encoders | push the robot forward by hand: the left counter **rises** and the right one **falls** (`MINIBOT_RIGHT_ENCODER_SIGN = -1`, as the Arduino firmware negates it). A wheel turned a full turn changes the count by about 1980 | flip the sign of the wheel that goes the wrong way; a change of 495 or 3960 instead of 1980 means another quadrature factor |
| 5 | The odometry | `odom→base_link` in RViz moves forward when you push forward and turns left when you turn counter-clockwise | check the signs and `MINIBOT_TRACK_WIDTH` |
| 6 | The motors (**wheels off the ground**) | give a goal; both wheels turn **forward** at about the same speed | flip `MINIBOT_*_MOTOR_SIGN` of the wheel that turns backwards; a wheel that does not move at low speed needs `MINIBOT_MIN_DUTY` raised |
| 7 | The speed loop | in a straight line the robot does not curve; it stops at the goal | gains: below |
| 8 | A mission, slowly | on the floor, with someone ready to cut the power, with low `rpp.max_linear_vel` and `rpp.desired_linear_vel` (a `micronav.yaml` next to the map in `storage/`, see micronav's `docs/PARAMETERS.md`) | |

**Tuning the wheel control.** `components/minibot_drivers/include/minibot/wheel_controller.hpp` says what each parameter does. The feed-forward is `speed / MINIBOT_MAX_WHEEL_SPEED`: measure the top speed of a wheel at full duty and set it. Then raise `MINIBOT_WHEEL_KP` until the speed follows the command quickly and starts to oscillate, back off by a third, and add `MINIBOT_WHEEL_KI` until the steady error disappears. The defaults are a first guess.

## The tests of the drivers

On a PC, no board and no ESP-IDF: `cmake -S test -B build/test && cmake --build build/test -j && ctest --test-dir build/test`. They need micronav (for its types) and download GoogleTest (or set `GOOGLETEST_DIR` to a copy). They cover frames of the laser with bad checksums and garbage, whole revolutions, reversed order and no-return ranges; straight lines, turns in place, arcs, counter wrap and signs of the odometry; and the controller against a first-order motor with a dead band.

## What was checked

| | State |
| --- | --- |
| The firmware builds for the S31 with `-Werror`, no warning from this code | checked (ESP-IDF v6.1, GCC 15.2): 1.38 MB, 31 % of the 2 MB partition free |
| `minibot_drivers` | 32 tests on a PC |
| The frame format of the Delta-2A | taken from the Arduino firmware's parser (`../firmware/src/xiaomi_lidar.cpp`); the code here is a new implementation of the same format. Not tested against a real scanner |
| The UART, the pulse counters (quadrature) and the PWM (`main/real_robot.cpp`) | **compiled, not run** |
| The pulse counter's `accum_count` flag (so the count is not limited to 16 bits) | used as documented in ESP-IDF; not run on the S31 |
| The clock synchronization with the agent (`rmw_uros_sync_session`), so that what is published carries the PC's time | written from the API, **not run** |
| Navigation and micro-ROS on the S31, with `/scan` and `/odom` from Gazebo | run for 30 minutes with micronav's `examples/ros_robot_s31` (the same code, other sensors): [micronav's `docs/ESP32_S31.md`](../../micronav/docs/ESP32_S31.md) |

## License

The sources of `components/minibot_drivers`, `main` and `test` keep the Apache-2.0 license of micronav, from where they were written (see their headers); the rest of this repository is CC BY-NC-SA 4.0 (see [`../LICENSE`](../LICENSE)).

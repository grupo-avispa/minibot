# Minibot firmware (ESP-IDF)

Firmware of the Minibot on an ESP32-S3 with [micro-ROS](https://micro.ros.org/), built with [PlatformIO](https://platformio.org/) on top of the **ESP-IDF** framework and the [`micro_ros_espidf_component`](https://github.com/micro-ROS/micro_ros_espidf_component), which is a **git submodule** under `components/`.

## Features

- **Differential base**: two brushed DC motors with encoders, MCPWM drivers and a PID per wheel, moved with `/cmd_vel`
- **Odometry**: integrated from the wheel encoders, published on `/odom` and as the `odom` to `base_link` transform on `/tf`
- **LIDAR**: 3irobotix Delta-2A, published on `/scan` as one `sensor_msgs/LaserScan` of 360 degrees per revolution
- **IMU**: BMI160 over I2C, published on `/imu/data_raw`
- **Reconnection**: if the Agent is lost, the robot stops and the ROS entities are created again when it comes back
- **WiFi portal**: at start the robot opens its own WiFi network for one minute, where you choose the network it has to join (see [WiFi portal](#wifi-portal))
- **Over-the-air update**: new firmware can be flashed through WiFi (see [docs/ota.md](docs/ota.md))
- **In-code configuration**: pins, mechanics and ROS names live in version-controlled headers under `include/`

| Direction | Topic           | Type                         |
| --------- | --------------- | ---------------------------- |
| Subscribe | `/cmd_vel`      | `geometry_msgs/TwistStamped` |
| Publish   | `/scan`         | `sensor_msgs/LaserScan`      |
| Publish   | `/odom`         | `nav_msgs/Odometry`          |
| Publish   | `/tf`           | `tf2_msgs/TFMessage`         |
| Publish   | `/imu/data_raw` | `sensor_msgs/Imu`            |

### Corrected odometry

The wheel odometry drifts in yaw whenever a wheel slips. The EKF of [`minibot_nav`](../ros/minibot_nav) (`ros2 launch minibot_nav ekf.launch.py`, also started by `bringup.launch.py`) fuses `/odom` with the yaw rate of `/imu/data_raw` and publishes the result on `/odom/corrected`. It runs on the host, not on the ESP32, and it does not publish the `odom` to `base_link` transform: the firmware keeps publishing it. At start the firmware measures the bias of the gyroscope for one second, so keep the robot still while it boots.

## Dependencies
- [PlatformIO](https://docs.platformio.org/) (Cross-platform build system). The official `espressif32@6.13.0` platform is pinned in `platformio.ini`
- `git`, `python3` and `curl` (needed to fetch the submodule, the toolchain and the udev rules)
- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/) (managed automatically by PlatformIO)
- [Robot Operating System (ROS) 2](https://docs.ros.org/en/rolling/) (middleware for robotics)
- [micro-ROS](https://micro.ros.org/) (ROS 2 client library for microcontrollers)
- ROS 2 build tools in the ESP-IDF Python environment (installed automatically, see [Setup](#setup))

## Getting the sources

This repository uses a git submodule for the micro-ROS component, so clone it recursively:

```bash
git clone --recurse-submodules https://github.com/grupo-avispa/minibot.git
cd minibot/firmware2
```

or, if you already cloned it:
```bash
git submodule update --init --recursive
```

To update the micro-ROS component to the latest upstream commit of its tracked branch:

```bash
git submodule update --remote components/micro_ros_espidf_component
```

> **Warning:** Updating the submodule can break the build. The component's `libmicroros.mk`, CMake setup and rclc API change between upstream commits, so you may need to adapt `build.sh`, `main/CMakeLists.txt` or your code (e.g. the `rcl_timer_callback_t` signature) and run `make -f libmicroros.mk clean` inside the component. Build and test before committing the new submodule pointer.

## Setup

Open the folder in VS Code with the [PlatformIO IDE extension](https://platformio.org/install/ide?install=vscode). When PlatformIO loads the project, [`scripts/sanitize_env.py`](scripts/sanitize_env.py) installs the Python build tools micro-ROS needs and strips any sourced ROS 2 environment, so there is nothing else to configure. On a fresh machine the very first build may fail once while PlatformIO creates its ESP-IDF environment: just build again.

The first build compiles micro-ROS from source and takes several minutes. See [docs/build-environment.md](docs/build-environment.md) for the details, the manual installation and building from a terminal with ROS 2 sourced.

### Linux: USB permissions

On Linux, install the PlatformIO udev rules once so you can flash and debug without `sudo`, then re-plug the board:

```bash
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER   # log out and back in afterwards
```


## Configuration

### WiFi portal

The WiFi network is chosen from the robot, not from the code:

1. At power on the robot opens an open WiFi network called `Minibot-XXXX` (the last bytes of its MAC) for **one minute**.
2. Join it with a phone or a laptop. The system opens the portal by itself; if it does not, browse to `http://192.168.4.1`.
3. Pick the network from the list (or type a hidden one), write the password and press **Connect**.
4. The robot tries the network. If it works, the credentials are stored in the flash, the page shows the new address and the robot network switches off. The robot joins the same network at every start.

Details that are worth knowing:

- The minute is extended while a phone is connected, so you do not lose the page.
- If the robot cannot connect to the stored network (for example the router is off or the password changed), the portal stays open, or opens again, until it connects. It keeps trying the stored network meanwhile.
- A wrong password never replaces a working one: the new credentials are stored only after they connect.
- While the robot looks for a network that is not there, the radio changes channel and the portal can be slow. This only happens when it has no network.
- The robot answers to its host name, the name of its access point in lower case (for example `minibot-1219.local` for `Minibot-1219`, through mDNS) and to its IP address, which is also in the log.
- To forget the stored network, erase only the NVS: `esptool.py erase_region 0x9000 0x6000` (the firmware stays).

The behaviour is set in [`include/config_transport.hpp`](include/config_transport.hpp): duration (`PORTAL_DURATION_S`), name prefix and password of the robot network, and an optional default network (`WIFI_SSID` and `WIFI_PASSWORD`, empty by default) used only if nothing was stored. The robot network is open so the phone does not ask for a password. Set `PORTAL_PASSWORD` if you do not want that: anybody near the robot could change its network during the minute.

### micro-ROS Agent (in code)

The micro-ROS Agent is found automatically by multicast discovery (`rmw_uros_discover_agent()`), so you do not need to know its IP; `AGENT_IP` and `AGENT_PORT` are only a fallback, used when no Agent answers the discovery request or when you disable it with `AGENT_DISCOVERY = false`:

```cpp
/// Fallback IP address of the micro-ROS Agent (dotted-decimal string), used only if discovery fails.
static constexpr char AGENT_IP[] = "192.168.0.150";

/// Fallback UDP port of the micro-ROS Agent (string, as required by the micro-ROS API).
static constexpr char AGENT_PORT[] = "9999";
```

The transport itself is selected in `platformio.ini` (`board_microros_transport = wifi`).

### Robot settings

Everything that depends on the hardware or on the ROS names is a `constexpr` in `include/`:

| File | Content |
| ---- | ------- |
| [`config_ros.hpp`](include/config_ros.hpp) | Domain id, node, topics, frames and periods |
| [`config_robot.hpp`](include/config_robot.hpp) | Motor pins, MCPWM, PID gains, wheel radius and axis length, speed limits |
| [`config_lidar.hpp`](include/config_lidar.hpp) | UART and PWM pins, desired speed of the LIDAR |
| [`config_imu.hpp`](include/config_imu.hpp) | I2C pins and address, measurement ranges |

At start the IMU log shows `IMU ready` and `Gyroscope bias: ...` (keep the robot still for that second). If it shows `IMU not detected`, `Unexpected chip identifier` or `IMU not running`, check the wiring and the address (`0x69` with SDO to VDDIO, `0x68` with SDO to GND). The log warns `Cannot read the IMU` if it stops answering later.

The `tf2_msgs` package is not part of micro-ROS: it lives in [`extra_packages/`](extra_packages) and `scripts/install_extra_packages.py` copies it into the component before building. After adding a package, rebuild micro-ROS from scratch (see [Rebuilding micro-ROS from scratch](#rebuilding-micro-ros-from-scratch)).

## Building and Flashing

Use the PlatformIO buttons in the VS Code status bar: **Build** (check icon), **Upload** (arrow icon) and **Serial Monitor** (plug icon).

From a terminal, the same tasks are `pio run`, `pio run -t upload` and `pio run -t monitor`. If your shell sources ROS 2, use [`./build.sh`](build.sh) instead of `pio`.

Once a firmware with the update server is on the robot, you can flash through WiFi with `./build.sh run -e esp32-s3-ota -t upload`. The first flash after getting this version must be by cable. See [docs/ota.md](docs/ota.md).

The board has 16 MB of flash. [`partitions.csv`](partitions.csv) holds two 3 MB application slots (for the update) and the NVS where the WiFi credentials are stored.

## Usage

### 1. Start the micro-ROS Agent

#### Option A: Docker Compose (recommended)

A [`docker-compose.yml`](docker-compose.yml) is provided with ready-to-use micro-ROS Agent services, so you don't need a local ROS 2 install to run the Agent:

| Service         | Purpose                                                                                |
| --------------- | -------------------------------------------------------------------------------------- |
| `udp-agent`     | UDP4 Agent on port `9999` (the fallback `AGENT_PORT`) with discovery enabled on port `7400` |
| `serial-agent0` | Serial Agent over `/dev/ttyUSB0`, for USB-connected boards                             |
| `base`          | `microros/base:rolling` dev container with the ROS 2 tooling                           |

Start the UDP Agent (used by the WiFi transport):

```bash
docker compose up udp-agent
```

Or the serial Agent, if you flashed with the serial transport instead:

```bash
docker compose up serial-agent0
```

Both containers use `network_mode: host` so the Agent is reachable at the host machine's IP and receives the multicast discovery requests of the board. If your network blocks multicast, set that IP as the fallback `AGENT_IP` in `config_transport.hpp`. Stop them with `docker compose down`.

#### Option B: Native `ros2 run`

On a machine with ROS 2 installed:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 9999 --discovery 7400
```

### 2. Verify Connection

Monitor device output:
```bash
./build.sh run -t monitor
```

You should see the WiFi connection, the LIDAR speed and the connection with the Agent:
```
I (4484) wifi: Connected to WiFi SSID 'your_ssid'
I (6120) ros_node: micro-ROS Agent found by discovery
I (8420) ros_node: Connected to the micro-ROS Agent
I (10100) xiaomi_lidar: Speed 315 RPM (desired 315), duty 6880
```

And on the ROS 2 side (use the `ROS_DOMAIN_ID` of `config_ros.hpp`):
```bash
ros2 topic hz /scan
ros2 topic echo /odom
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

## Debugging (ESP32-S3 built-in JTAG)

The ESP32-S3 has a USB-Serial/JTAG peripheral, so no external probe is needed. `platformio.ini` is already configured with `debug_tool = esp-builtin`.

1. Connect the cable to the port labelled **USB** (native, GPIO19/20), not the one labelled **UART**. `lsusb` must show `303a:1001 Espressif USB JTAG/serial debug unit`.
2. Flash the firmware: `./build.sh run -t upload`. GDB does **not** flash (`debug_load_mode = manual`), so re-flash after every code change, otherwise you debug the old binary.
3. In VS Code, run **PIO Debug**. Execution stops at `app_main()`. From the CLI: `./build.sh debug --interface=gdb -x .pioinit`.

The debug settings in `platformio.ini` work around problems of the default tooling, so keep them together:

| Setting                                                     | Why                                                                                                        |
| ----------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| `platform = espressif32@6.13.0`                             | The unpinned `espressif32` may resolve to a fork whose SCons breaks with older PlatformIO Core             |
| `platform_packages = ...tool-openocd-esp32@2.1200.20230419` | The default OpenOCD 0.11 resets the USB-JTAG on `reset halt` and GDB loses the target                      |
| `debug_port = :3333`                                        | PlatformIO Core 6.2 starts OpenOCD in pipe mode with `gdb port pipe`, which OpenOCD 0.12 no longer accepts |
| `debug_load_mode = manual`                                  | OpenOCD fails to erase the flash when GDB runs `load`                                                      |

## Task architecture

| Task            | Core | Priority | Purpose                                                              |
| --------------- | ---- | -------- | -------------------------------------------------------------------- |
| **micro_ros**   | 1    | 5        | Connection with the Agent, scan assembly, timers and executor         |
| **lidar_serial**| 0    | 1        | Reads the LIDAR UART, controls its speed and joins the scan chunks    |
| `pid_loop`      | -    | timer    | One `esp_timer` per motor runs the speed PID every 10 ms              |

The LIDAR task receives chunks of about 22 degrees (about 85 per second) and joins them into a full revolution (`ScanAssembler`). The last complete revolution waits in a queue of one element and the micro-ROS task publishes it. If the network delays the publication, the older revolution is replaced as a whole: the scan is never published with missing chunks. The log of the LIDAR shows `scans dropped`, the number of revolutions replaced that way.

## Project structure

```
.
├── main/
│   ├── main.cpp                     # builds the configuration and starts the devices and the node
│   ├── ros_node.hpp / ros_node.cpp  # micro-ROS node: entities, reconnection, publishers, /cmd_vel
│   └── idf_component.yml            # bdc_motor and pid_ctrl managed components
├── include/                         # config_*.hpp (hardware and ROS settings), macros.hpp
├── lib/
│   ├── motors/                      # BdcMotor (MCPWM + PCNT + PID) and DiffBase (kinematics, odometry)
│   ├── lidar/                       # XiaomiLidar driver, frame parser and ScanAssembler
│   ├── imu/                         # Bmi160 driver
│   ├── wifi/                        # WifiManager: station, temporary access point and stored credentials
│   └── web/                         # WebServer (portal and update) and DnsServer
├── extra_packages/tf2_msgs/         # ROS package added to the micro-ROS build
├── docs/                            # build environment and over-the-air update
├── components/micro_ros_espidf_component/  # micro-ROS component (git submodule)
├── partitions.csv                   # two application slots for the update
├── scripts/                         # PlatformIO pre-scripts and ota_upload.py
├── app-colcon.meta                      # micro-ROS (rmw) build configuration
└── platformio.ini
```

## Troubleshooting

### `rcl/rcl.h: No such file or directory`
The micro-ROS component is not registered. Ensure the submodule is checked out (`git submodule update --init --recursive`) so it lives under `components/micro_ros_espidf_component/`.

### `ModuleNotFoundError: No module named 'catkin_pkg'` (or `colcon` / `empy`)
The ROS 2 build tools are missing from the ESP-IDF Python environment. They are normally installed automatically; build again, or see [docs/build-environment.md](docs/build-environment.md) to install them manually.

### `Could not find ROS middleware implementation 'rmw_cyclonedds_cpp'` / host `/opt/ros` packages
A system ROS 2 environment is leaking into the isolated micro-ROS build. See [docs/build-environment.md](docs/build-environment.md#building-on-a-machine-with-ros-2-sourced) and build with [`build.sh`](build.sh), which strips the ROS environment and `PATH`.

### `No module named 'SCons.Tool.FortranCommon'`
PlatformIO resolved `platform = espressif32` to a fork that is incompatible with your PlatformIO Core. Keep the platform pinned (`espressif32@6.13.0`) as in `platformio.ini`.

### Debug: `Remote communication error. Target disconnected` / `LIBUSB_ERROR_NO_DEVICE`
- Use the **USB** port, not **UART**, and check `lsusb | grep 303a:1001`.
- Make sure the OpenOCD 0.12 package and `debug_port = :3333` from [Debugging](#debugging-esp32-s3-built-in-jtag) are present in `platformio.ini`.
- Install the udev rules (see [Setup](#linux-usb-permissions)) and press RESET on the board, or re-plug it, if the USB device is stuck.

### Debug: `Failed to erase flash` / `Error erasing flash with vFlashErase packet`
GDB must not flash. Keep `debug_load_mode = manual` and flash with `./build.sh run -t upload`.

### `Flash memory size mismatch detected`
`sdkconfig.esp32-s3-devkitc-1` and `board_upload.flash_size` in `platformio.ini` are set to 16 MB, which is the flash of the board of the Minibot. If your module has another size, change both and the sizes in [`partitions.csv`](partitions.csv).

### Connection Issues
- Join the `Minibot-XXXX` network during the first minute and check the WiFi in the portal. If the robot cannot connect it opens the portal again.
- Check the log for `micro-ROS Agent found by discovery`. If it shows `discovery failed`, the board and the Agent are not on the same multicast-enabled network: fix that or set the fallback `AGENT_IP`/`AGENT_PORT` in `config_transport.hpp`.
- Ensure the micro-ROS Agent is running and reachable: `ping <agent_ip>`.
- Confirm both device and Agent use the same `ROS_DOMAIN_ID`.

### Rebuilding micro-ROS from scratch
```bash
./build.sh run -t clean-microros   # then rebuild
```

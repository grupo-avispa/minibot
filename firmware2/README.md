# ESP32 micro-ROS template using PlatformIO
![ROS2](https://img.shields.io/badge/ros2-rolling-blue?logo=ros&logoColor=white)
![Espressif](https://img.shields.io/badge/Espressif-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![License](https://img.shields.io/github/license/grupo-avispa/micro-ros-esp32-template)

A professional-grade firmware template for ESP32 microcontrollers running [micro-ROS](https://micro.ros.org/) with FreeRTOS multitasking support. Built with [PlatformIO](https://platformio.org/) on top of the **ESP-IDF** framework, this template provides a solid foundation for building distributed robotics systems with ROS 2 integration.

> **Note:** This template uses the ESP-IDF framework (`framework = espidf`) together with the [`micro_ros_espidf_component`](https://github.com/micro-ROS/micro_ros_espidf_component), which is vendored as a **git submodule** under `components/`. It is **not** the Arduino-based `micro_ros_platformio` library.

## Features

- **micro-ROS Integration**: Full ROS 2 publisher/subscriber capabilities over WiFi
- **ESP-IDF native**: Uses ESP-IDF APIs (`esp_log`, FreeRTOS, `esp_wifi`) directly
- **In-code configuration**: WiFi and Agent settings live in a version-controlled header
- **Modular WiFi library**: Reusable, self-contained station bring-up under `lib/wifi/`
- **FreeRTOS Multitasking**: Concurrent task execution with priority-based scheduling
- **micro-ROS as a submodule**: Reproducible builds, kept in sync with upstream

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
git clone --recurse-submodules https://github.com/grupo-avispa/micro-ros-esp32-template.git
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

### WiFi and Agent (in code)

WiFi credentials are defined in [`include/config_transport.hpp`](include/config_transport.hpp). The firmware brings up the WiFi station itself (`wifi_connect()` in `main.cpp`), so there is no need to use `menuconfig` for these. The micro-ROS Agent is found automatically by multicast discovery (`rmw_uros_discover_agent()`), so you do not need to know its IP; `AGENT_IP` and `AGENT_PORT` are only a fallback, used when no Agent answers the discovery request or when you disable it with `AGENT_DISCOVERY = false`:

```cpp
/// WiFi network SSID (network name).
static constexpr char WIFI_SSID[] = "YOUR_SSID";

/// WiFi network password (WPA/WPA2).
static constexpr char WIFI_PASSWORD[] = "YOUR_PASSWORD";

/// Fallback IP address of the micro-ROS Agent (dotted-decimal string), used only if discovery fails.
static constexpr char AGENT_IP[] = "192.168.0.150";

/// Fallback UDP port of the micro-ROS Agent (string, as required by the micro-ROS API).
static constexpr char AGENT_PORT[] = "9999";
```

The transport itself is selected in `platformio.ini` (`board_microros_transport = wifi`).

> **Security:** `config_transport.hpp` holds your WiFi credentials. Avoid committing real credentials to a public repository.

### ROS 2 node settings

Node-level parameters are defined in [`include/config_ros.hpp`](include/config_ros.hpp):

```cpp
/// ROS 2 Domain ID for network isolation (0-232)
static constexpr uint32_t ROS_DOMAIN_ID = 0;

/// ROS 2 Node name
static char ROS_NODE_NAME[] = "esp32_node";
```

## Building and Flashing

Use the PlatformIO buttons in the VS Code status bar: **Build** (check icon), **Upload** (arrow icon) and **Serial Monitor** (plug icon).

From a terminal, the same tasks are `pio run`, `pio run -t upload` and `pio run -t monitor`. If your shell sources ROS 2, use [`./build.sh`](build.sh) instead of `pio`.

## Usage

### 1. Start the micro-ROS Agent

#### Option A: Docker Compose (recommended)

A [`docker-compose.yml`](docker-compose.yml) is provided with ready-to-use micro-ROS Agent services, so you don't need a local ROS 2 install to run the Agent:

| Service         | Purpose                                                                                |
| --------------- | -------------------------------------------------------------------------------------- |
| `udp-agent`     | UDP4 Agent on port `9999` (the fallback `AGENT_PORT`) with discovery enabled on port `7400` |
| `serial-agent0` | Serial Agent over `/dev/ttyUSB0`, for USB-connected boards                             |
| `base`          | `microros/base:rolling` dev container with the ROS 2 tooling                           |

Start the UDP Agent (used by the WiFi transport in this template):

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

You should see the node come up and start publishing:
```
I (1234) micro_ros: micro-ROS node 'esp32_node' ready, publishing on /esp32/counter
I (2234) micro_ros: Publishing: 0
I (3234) micro_ros: Publishing: 1
```

And on the ROS 2 side:
```bash
ros2 topic echo /esp32/counter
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

## The example: a timer-driven publisher

[`main/main.cpp`](main/main.cpp) implements a minimal `std_msgs/Int32` publisher running inside a dedicated FreeRTOS task (`micro_ros_task`):

1. `app_main()` brings up WiFi via the `wifi` library and spawns the micro-ROS task.
2. The task initializes the node, a publisher on `/esp32/counter`, a 1 Hz timer and an executor.
3. On every timer tick, `timer_callback()` publishes an incrementing counter.

Error handling uses the `RCCHECK` / `RCSOFTCHECK` macros from [`include/macros.hpp`](include/macros.hpp), which log via `ESP_LOG` and abort the task on fatal errors.

The WiFi station bring-up is isolated in a self-contained, reusable PlatformIO library ([`lib/wifi/`](lib/wifi/)) that takes the credentials as parameters:

```cpp
wifi_connect(WIFI_SSID, WIFI_PASSWORD, WIFI_MAXIMUM_RETRY);
```

To publish your own data, create additional publishers/subscribers in `micro_ros_task()` and add them to the executor:

```cpp
RCCHECK(rclc_publisher_init_default(
    &my_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
    "my_topic"));
```

## Task Architecture

The example runs a single micro-ROS task; add your own FreeRTOS tasks (sensor reading, processing, etc.) and communicate with the executor through thread-safe queues.

| Task          | Priority | Purpose                                   |
| ------------- | -------- | ----------------------------------------- |
| **uros_task** | 5        | Runs the micro-ROS node, timer & executor |

## Project structure

```
.
├── main/
│   └── main.cpp                     # micro-ROS node, publisher and FreeRTOS task + app_main
├── include/
│   ├── config_ros.hpp               # ROS 2 node settings (name, domain id)
│   ├── config_transport.hpp         # WiFi credentials and micro-ROS Agent address
│   └── macros.hpp                   # RCCHECK / RCSOFTCHECK error-handling macros
├── lib/
│   └── wifi/                        # self-contained WiFi station library
│       ├── wifi.hpp
│       └── wifi.cpp
├── components/
│   └── micro_ros_espidf_component/  # micro-ROS component (git submodule)
├── build.sh                         # PlatformIO wrapper that strips the host ROS environment
├── docs/                            # extra documentation (build environment)
├── scripts/sanitize_env.py          # PlatformIO pre-script: installs Python deps, strips host ROS env
├── custom.meta                      # micro-ROS (rmw) build configuration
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

### `Flash memory size mismatch detected. Expected 8MB, found 2MB!`
`sdkconfig.esp32-s3-devkitc-1` is set to 2 MB. Set the real size of your module with `./build.sh run -t menuconfig` (Serial flasher config) if it has more.

### Connection Issues
- Verify WiFi credentials in `include/config_transport.hpp`.
- Check the log for `micro-ROS Agent found by discovery`. If it shows `discovery failed`, the board and the Agent are not on the same multicast-enabled network: fix that or set the fallback `AGENT_IP`/`AGENT_PORT` in `config_transport.hpp`.
- Ensure the micro-ROS Agent is running and reachable: `ping <agent_ip>`.
- Confirm both device and Agent use the same `ROS_DOMAIN_ID`.

### Rebuilding micro-ROS from scratch
```bash
./build.sh run -t clean-microros   # then rebuild
```

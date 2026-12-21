# Build environment

How the build environment is prepared, and what to do when the automatic setup is not enough. For everyday use, the PlatformIO buttons in the VS Code status bar (Build, Upload, Monitor) are all you need; see the [README](../README.md#building-and-flashing).

## Python dependencies (automatic)

The `micro_ros_espidf_component` **builds micro-ROS from source** on the first build using the ROS 2 build tools (colcon/ament/rosidl). These must be available in the **Python environment that ESP-IDF uses** (PlatformIO ships its own, e.g. `~/.platformio/penv/.espidf-<version>`).

[`scripts/sanitize_env.py`](../scripts/sanitize_env.py) is a PlatformIO `pre:` script that installs whatever is missing every time PlatformIO loads the project, from the CLI or from the VS Code extension:

- In the ESP-IDF venv: ESP-IDF's `requirements.core.txt` (includes `idf-component-manager` and `kconfgen`), `catkin_pkg`, `colcon-common-extensions`, `lark`, `empy` and `numpy`.
- In PlatformIO's main venv: `intelhex`, needed by esptool to package the firmware.

PlatformIO creates the ESP-IDF venv *after* that script runs, so on a fresh machine the first run only prints a warning and may fail. Run the build again (or reload the VS Code window) and it installs everything.

### Manual installation

If you prefer to install them yourself:

```bash
# Locate the Python used by your PlatformIO ESP-IDF install (adjust the version):
PY=~/.platformio/penv/.espidf-5.5.3/bin/python3

$PY -m pip install catkin_pkg lark-parser "empy==3.3.4" colcon-common-extensions numpy
# ESP-IDF's own Python requirements and the component manager (the rolling branch of the
# component ships an idf_component.yml, so ESP-IDF needs idf-component-manager):
$PY -m pip install -r ~/.platformio/packages/framework-espidf/tools/requirements/requirements.core.txt

# esptool (used by PlatformIO to package the firmware) needs intelhex in PlatformIO's main env:
~/.platformio/penv/bin/python -m pip install intelhex
```

> `empy` was pinned to `3.3.4` because 4.x releases were incompatible with `rosidl` on older distros. The `rolling` build was verified with `empy` 4.2.1.

## Building on a machine with ROS 2 sourced

If your shell sources a system ROS 2 (`/opt/ros/...` or a colcon workspace), its environment variables **and** its entries in `PATH` leak into the isolated micro-ROS build and break it (CMake's `find_package` searches the parent of every `PATH` entry, pulling in host ROS packages).

`scripts/sanitize_env.py` strips that environment for every PlatformIO entry point, so the VS Code buttons and plain `pio` work even with ROS 2 sourced. The [`build.sh`](../build.sh) wrapper does the same before invoking PlatformIO and is useful when you need the cleanup to apply to PlatformIO itself (for example, from a terminal where ROS 2 is sourced):

```bash
./build.sh run              # build
./build.sh run -t upload    # build and flash
./build.sh run -t monitor   # open the serial monitor
```

## Notes

- The first build compiles micro-ROS from source and takes several minutes. If you add the submodule or change `app-colcon.meta` after a previous build, delete `.pio/build` so CMake reconfigures.
- To rebuild micro-ROS from scratch: `./build.sh run -t clean-microros`, then build again.

"""TODO: remove this script (and its entry in platformio.ini) once the micro_ros_espidf_component
has a `lyrical` branch: it will pin the ROS repositories itself and this workaround is unneeded.

Pin ros2_tracing to a known-good commit for the micro-ROS build.

libmicroros.mk runs `git clone -b rolling https://github.com/ros2/ros2_tracing`, which
always fetches the latest commit. Since 4c84a5e (2026-12-01) that repository contains the
`tracetools_launch_examples` package, which needs rclcpp and aborts the whole colcon build.

Instead of patching the micro_ros_espidf_component submodule, this script keeps a local
clone whose `rolling` branch points to the last good commit and tells git (through
environment variables, inherited by CMake -> make -> git) to use it in place of the GitHub
URL. It only matters when micro-ROS is built from scratch.
"""
import os
import subprocess

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

URL = "https://github.com/ros2/ros2_tracing"
PINNED_COMMIT = "9aa6a7f"  # parent of 4c84a5e "Split tracetools_launch examples..."

cache = os.path.join(env.subst("$PROJECT_DIR"), ".pio", "ros2_tracing_pinned")  # noqa: F821


def git(*args, cwd=None):
    subprocess.run(["git", *args], cwd=cwd, check=True, stdout=subprocess.DEVNULL)


if not os.path.isdir(os.path.join(cache, ".git")):
    print(f"Creating pinned ros2_tracing clone at {cache}")
    git("clone", "--quiet", URL, cache)
git("checkout", "--quiet", "-B", "rolling", PINNED_COMMIT, cwd=cache)

os.environ["GIT_CONFIG_COUNT"] = "1"
os.environ["GIT_CONFIG_KEY_0"] = f"url.{cache}.insteadOf"
os.environ["GIT_CONFIG_VALUE_0"] = URL

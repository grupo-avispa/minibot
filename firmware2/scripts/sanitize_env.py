"""Strip the host ROS 2 environment before PlatformIO configures the project.

The micro_ros_espidf_component builds micro-ROS from source with colcon/ament. A sourced
host ROS 2 environment (env vars and /opt/ros entries in PATH) leaks into that isolated
build and breaks it. This runs for every PlatformIO entry point (CLI and the VS Code
extension), so it does not depend on using build.sh.
"""
import os
import re

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

ROS_VARS = (
    "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION", "ROS_DOMAIN_ID",
    "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_LOCALHOST_ONLY", "AMENT_PREFIX_PATH",
    "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "ROS_PACKAGE_PATH", "PYTHONPATH",
    "LD_LIBRARY_PATH", "_colcon_cd_root",
)

for var in ROS_VARS:
    os.environ.pop(var, None)

os.environ["PATH"] = os.pathsep.join(
    p for p in os.environ.get("PATH", "").split(os.pathsep)
    if not re.search(r"/opt/ros/|_ws/install/|/ros2/", p)
)
# Without this, rmw_implementation defaults to rmw_fastrtps_cpp, which is not built.
os.environ["RMW_IMPLEMENTATION"] = "rmw_microxrcedds"


# --- Python dependencies -------------------------------------------------------------
# The micro-ROS component needs the ROS 2 build tools and ESP-IDF's own requirements in
# the ESP-IDF Python venv, and esptool needs intelhex in PlatformIO's main venv. Install
# whatever is missing so no manual setup is needed. The ESP-IDF venv is created by the
# platform *after* this script runs, so on a fresh machine the first run only warns and
# the next run (e.g. reopening VS Code or re-running the build) installs the packages.
import glob
import subprocess
import sys

IDF_REQUIREMENTS = os.path.join(
    os.path.expanduser("~"), ".platformio", "packages", "framework-espidf", "tools",
    "requirements", "requirements.core.txt")

# import name -> pip requirement
IDF_VENV_PACKAGES = {
    "idf_component_manager": None,  # Provided by requirements.core.txt.
    "kconfgen": None,  # Provided by requirements.core.txt.
    "catkin_pkg": "catkin_pkg",
    "colcon_core": "colcon-common-extensions",
    "lark": "lark",
    "em": "empy",
    "numpy": "numpy",
}


def _missing(python, modules):
    code = (
        "import importlib.util as u, sys; "
        "print(' '.join(m for m in sys.argv[1:] if u.find_spec(m) is None))")
    out = subprocess.run([python, "-c", code, *modules], capture_output=True, text=True)
    return out.stdout.split() if out.returncode == 0 else list(modules)


def _pip(python, *args):
    print("sanitize_env: pip install " + " ".join(args))
    subprocess.check_call([python, "-m", "pip", "install", "-q", *args])


try:
    if _missing(sys.executable, ["intelhex"]):
        _pip(sys.executable, "intelhex")

    venvs = glob.glob(os.path.join(
        os.path.expanduser("~"), ".platformio", "penv", ".espidf-*", "bin", "python"))
    if not venvs:
        print("sanitize_env: ESP-IDF Python venv not created yet; Python dependencies "
              "will be installed on the next run (re-run the build if it fails now).")
    for python in venvs:
        missing = _missing(python, list(IDF_VENV_PACKAGES))
        if not missing:
            continue
        if any(IDF_VENV_PACKAGES[m] is None for m in missing) and os.path.isfile(
                IDF_REQUIREMENTS):
            _pip(python, "-r", IDF_REQUIREMENTS)
        extra = [IDF_VENV_PACKAGES[m] for m in missing if IDF_VENV_PACKAGES[m]]
        if extra:
            _pip(python, *extra)
except (OSError, subprocess.CalledProcessError) as exc:
    print("sanitize_env: could not install Python dependencies automatically: %s" % exc)

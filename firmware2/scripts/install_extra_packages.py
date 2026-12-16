"""Make the ROS packages of extra_packages/ part of the micro-ROS build.

The micro_ros_espidf_component only builds the packages found in its own extra_packages
folder, which is ignored by its git repository. This copies the packages of the project
(for example tf2_msgs, which the /tf publisher needs) there before every build, so the
submodule never has to be modified.
"""
import os
import shutil

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

project_dir = env.subst("$PROJECT_DIR")  # noqa: F821
source = os.path.join(project_dir, "extra_packages")
target = os.path.join(
    project_dir, "components", "micro_ros_espidf_component", "extra_packages")

if os.path.isdir(source) and os.path.isdir(target):
    for name in os.listdir(source):
        package = os.path.join(source, name)
        if os.path.isdir(package):
            shutil.copytree(package, os.path.join(target, name), dirs_exist_ok=True)

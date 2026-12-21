# minibot_description

## Overview

This package contains the description (mechanical, kinematic, visual, etc.) in URDF/xacro format of the Minibot robot: geometry from the CAD, sensor frames and real meshes. Together with `robot_state_publisher`, it publishes the fixed TF `base_link → laser_link`.

## Usage

Just launch the file according to your needs.

For example:

	ros2 launch minibot_description state_publisher.launch.py

To see the model in RViz with sliders for the wheels, without the robot:

	ros2 launch minibot_description view.launch.py

`state_publisher.launch.py` accepts `namespace`, `use_sim_time` and `model` (another xacro that includes the default one).

## Links

The model is split in `urdf/minibot.xacro` (links, joints and materials) and `urdf/minibot_calibration.xacro` (measurements, frames, masses and inertias taken from the CAD, with the source of each datum).

The LiDAR is a single link, `laser_link`, which is the frame of `/scan` and carries the meshes. Its joint with `base_link` is only the position of the sensor (`lidar_xyz`, mostly its height): it has the same orientation as the robot. The 0° of the sensor does not point to the front of the robot, so the firmware publishes the scan already turned (`LIDAR_FRONT_ANGLE_DEG` in `firmware2/include/config_lidar.hpp`).


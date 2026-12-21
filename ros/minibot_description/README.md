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

The LiDAR is a single link, `laser_link`, which is the frame of `/scan` and carries the meshes. Its joint with `base_link` holds the position of the sensor (`lidar_xyz`) and `lidar_zero_yaw` (in the calibration xacro), the rotation of the 0° of the LiDAR with respect to the x axis of the robot. The meshes and the inertia are turned back by the same angle, so the model keeps its CAD orientation.


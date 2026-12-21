# minibot_nav

## Overview

This package holds the launch files and the configuration to run SLAM Toolbox (mapping) and the Navigation2 stack with AMCL (navigation on a saved map) on a Minibot robot. It requires the micro-ROS agent and `minibot_description` to be running.

## Usage

  * To be able to navigate you have to create a map using SLAM Toolbox. This can be done running `ros2 launch minibot_nav slam.launch.py`. When the map is done, save it with `ros2 run nav2_map_server map_saver_cli -f <path>` while SLAM is running.
  * The step-by-step guide to map with the keyboard teleop and RViz is in the [main README](../../README.md#mapping-with-keyboard-teleop-and-rviz).
  * To launch the navigation stack on a saved map, run `ros2 launch minibot_nav bringup.launch.py map:=$HOME/maps/my_map.yaml`.
  * To visualize everything, run `ros2 launch minibot_nav rviz.launch.py`. In RViz, *2D Pose Estimate* sets the initial pose (`/initialpose`) and *Nav2 Goal* sends a goal (`/goal_pose`).

| Launch | Arguments | Description |
|---|---|---|
| `slam.launch.py` | `use_sim_time` | SLAM Toolbox *online async*. It is a *lifecycle* node: the launch configures and activates it |
| `bringup.launch.py` | `namespace`, `map` (path to the `.yaml`), `use_sim_time`, `params_file`, `log_level` | `navigation.launch.py` with the map: `map_server`, AMCL and navigation |
| `navigation.launch.py` | `namespace`, `map` (empty = no AMCL), `use_sim_time`, `params_file`, `autostart`, `use_respawn`, `log_level` | Only the Nav2 servers that are needed and `lifecycle_manager_navigation` |
| `ekf.launch.py` | `namespace`, `use_sim_time`, `params_file` | `robot_localization` EKF that fuses `odom` and `imu/data_raw` and publishes `odom/corrected`. `bringup.launch.py` starts it |
| `rviz.launch.py` | `use_sim_time`, `rviz_config` | RViz with map, costmaps, plan, LiDAR and AMCL particles |

## Parameters

| File | Notes |
|---|---|
| [`params/slam.yaml`](params/slam.yaml) | Tuned for the Delta-2A (5 Hz) and wheel-only odometry |
| [`params/ekf.yaml`](params/ekf.yaml) | Fuses the speeds of the wheel odometry with the yaw rate of the gyroscope. It does not publish the `odom` to `base_link` transform, the firmware does |
| [`params/nav2.yaml`](params/nav2.yaml) | Differential robot of Ø 22 cm. `enable_stamped_cmd_vel: true` (the ESP32 uses `TwistStamped`). The `collision_monitor` publishes on `cmd_vel` |

## Navigation plugins

The Nav2 servers launched are `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother` and `collision_monitor`, chained as `cmd_vel_nav` → `cmd_vel_smoothed` → `cmd_vel`. `smoother_server`, `waypoint_follower` and `docking_server` are not started to avoid overloading the laptop. The parameters of each plugin can be found in `nav2.yaml`.


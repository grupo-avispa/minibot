Changelog
=========

Unreleased
----------

Added
^^^^^

* ``lib/motors``: ``BdcMotor`` (MCPWM driver, PCNT quadrature decoder and incremental PID per wheel) and ``DiffBase`` (velocity commands to wheel speeds, odometry integrated from the encoders).
* ``lib/lidar``: ``XiaomiLidar`` driver for the Delta-2A, ``xiaomi::FrameParser`` and ``ScanAssembler``, which joins the chunks of a revolution into a 400 sample ``LaserScan``.
* ``lib/imu``: ``Bmi160`` driver over the ESP-IDF I2C master.
* ``main/ros_node.cpp``: ``RosNode`` with the ``/scan``, ``/odom``, ``/tf`` and ``/imu/data_raw`` publishers, the ``/cmd_vel`` subscription and a reconnection state machine.
* ``include/config_robot.hpp``, ``include/config_lidar.hpp`` and ``include/config_imu.hpp``: hardware settings as ``constexpr``.
* ``extra_packages/tf2_msgs`` and ``scripts/install_extra_packages.py``, which copies it into the micro-ROS component before the build.

* ``Bmi160``: start of the sensors before their configuration (as the datasheet requires), read back of the configuration registers, check of ``PMU_STATUS`` and ``ERR_REG``, and gyroscope bias estimated at start (``IMU_CALIBRATION_SAMPLES``).
* ``/imu/data_raw``: ``angular_velocity_covariance`` and ``linear_acceleration_covariance`` (``IMU_GYRO_VARIANCE`` and ``IMU_ACCEL_VARIANCE``).

Changed
^^^^^^^

* The EKF configuration moved to ``ros/minibot_nav/params/ekf.yaml`` and publishes ``/odom/corrected``.

* ``include/config_ros.hpp`` defines the node name, topics, frames, periods and odometry covariances of the Minibot.
* ``app-colcon.meta`` (the file the ESP-IDF component reads, not ``custom.meta``) limits the entities to the ones the firmware uses and sets the stream history.

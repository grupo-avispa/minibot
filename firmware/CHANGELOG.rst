Changelog
=========

Unreleased
----------

Added
^^^^^

* ``RosNode::stopIfCommandIsStale()``: the robot stops when no ``/cmd_vel`` arrives for ``CMD_VEL_TIMEOUT_MS`` (500 ms). Before, a controller that died or a WiFi that dropped left the robot with the last velocity (it only stopped when the Agent was lost).

* ``/info`` returns a ``diagnostics`` field with the scan frames received, the frames rejected by the checksum and the revolutions dropped (``XiaomiLidar::diagnostics()``, ``WebServer::setDiagnostics()``).

* ``lib/motors``: ``BdcMotor`` (MCPWM driver, PCNT quadrature decoder and incremental PID per wheel) and ``DiffBase`` (velocity commands to wheel speeds, odometry integrated from the encoders).
* ``lib/lidar``: ``XiaomiLidar`` driver for the Delta-2A, ``xiaomi::FrameParser`` and ``ScanAssembler``, which joins the chunks of a revolution into a 400 sample ``LaserScan``.
* ``lib/imu``: ``Bmi160`` driver over the ESP-IDF I2C master.
* ``main/ros_node.cpp``: ``RosNode`` with the ``/scan``, ``/odom``, ``/tf`` and ``/imu/data_raw`` publishers, the ``/cmd_vel`` subscription and a reconnection state machine.
* ``include/config_robot.hpp``, ``include/config_lidar.hpp`` and ``include/config_imu.hpp``: hardware settings as ``constexpr``.
* ``extra_packages/tf2_msgs`` and ``scripts/install_extra_packages.py``, which copies it into the micro-ROS component before the build.

* ``Bmi160``: start of the sensors before their configuration (as the datasheet requires), read back of the configuration registers, check of ``PMU_STATUS`` and ``ERR_REG``, and gyroscope bias estimated at start (``IMU_CALIBRATION_SAMPLES``).
* ``/imu/data_raw``: ``angular_velocity_covariance`` and ``linear_acceleration_covariance`` (``IMU_GYRO_VARIANCE`` and ``IMU_ACCEL_VARIANCE``).

* ``include/config_imu.hpp``: the IMU I2C lines are now ``IMU_I2C_SDA_GPIO = 9`` and ``IMU_I2C_SCL_GPIO = 10``, and ``IMU_I2C_ADDRESS`` is ``0x68`` (verified on the board).

* ``lib/wifi``: ``WifiManager`` replaces ``wifi_connect()``. It brings up a temporary access point (``Minibot-XXXX``, ``PORTAL_DURATION_S`` seconds, extended while a phone is connected and kept while there is no network) next to the station, stores the credentials in the NVS once they work, restores the previous ones if the new ones fail, and registers the mDNS name, which is the name of the access point in lower case (``minibot-xxxx.local``).
* ``lib/web``: ``WebServer`` (portal page, ``/scan``, ``/save``, ``/status``, ``/info`` and ``POST /update``) and ``DnsServer``, which answers every name with the address of the robot so phones open the portal. The DHCP server advertises the portal (option 114).
* Over-the-air update: ``POST /update`` with HTTP basic authentication (``UPDATE_USER`` and ``UPDATE_PASSWORD``), ``esp_ota_*`` into the inactive slot and rollback (``esp_ota_mark_app_valid_cancel_rollback()`` once the WiFi is up). ``scripts/ota_upload.py`` and the ``esp32-s3-ota`` environment of ``platformio.ini`` upload through WiFi. See ``docs/ota.md``.
* ``partitions.csv``: two 3 MB application slots; flash size set to 16 MB in ``platformio.ini`` and ``sdkconfig.esp32-s3-devkitc-1``, with ``CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE``.
* ``espressif/mdns`` managed component.

Changed
^^^^^^^

* The folder ``firmware2`` is now ``firmware`` and the previous Arduino firmware (``firmware/``, ESP32, with the OLED, LED and audio module) was removed. The path of the submodule ``micro_ros_espidf_component`` is ``firmware/components/micro_ros_espidf_component``.

* ``ROS_DOMAIN_ID`` is 42 (it was 11), the same as ``firmware/docker-compose.yml`` and the default of ``ros/docker-compose.yml`` and ``ros/.env.example``.

* ``XiaomiLidar`` joins the chunks of each revolution in its own task (``ScanAssembler``) and leaves the last complete one in a queue of one element (``receiveScan()``, ``CompletedScan``, ``droppedScans()``). ``LIDAR_QUEUE_LENGTH`` and ``Config::queue_length`` were removed. The ``/scan`` stamp is the time the revolution was completed.

* ``/cmd_vel`` is now ``geometry_msgs/TwistStamped`` (``RosNode::cmdVelCallback``, ``CMD_VEL_FRAME_CAPACITY`` in ``config_ros.hpp``): the latest Nav2 only publishes stamped velocities. A ``frame_id`` longer than the capacity is dropped.

* ``WIFI_SSID`` and ``WIFI_PASSWORD`` in ``include/config_transport.hpp`` are empty by default and only used if no network was stored; ``PORTAL_*`` and ``UPDATE_*`` were added. The host name is derived from the access point name, so there is no ``HOSTNAME`` setting.
* ``app_main()`` starts the IMU first (the gyroscope bias needs the robot still) and no longer blocks on the WiFi before starting the devices.
* ``CONFIG_LWIP_MAX_SOCKETS`` is 16 to leave room for the HTTP and DNS servers.

* The EKF configuration moved to ``ros/minibot_nav/params/ekf.yaml`` and publishes ``/odom/corrected``.

* ``include/config_ros.hpp`` defines the node name, topics, frames, periods and odometry covariances of the Minibot.
* ``app-colcon.meta`` (the file the ESP-IDF component reads, not ``custom.meta``) limits the entities to the ones the firmware uses and sets the stream history.

Fixed
^^^^^

* ``RosNode`` looks for the Agent by discovery again while it waits for it. It did it only once at start: if the Agent started later (or changed its address), the robot stayed with the static ``AGENT_IP`` and never connected until it was restarted.

* ``/scan`` is published turned by ``LIDAR_FRONT_ANGLE_DEG`` (106 degrees, ``config_lidar.hpp``) so its 0 degrees point to the front of the robot and ``laser_link`` has the orientation of ``base_link``. The angle was measured by moving the robot forward and backward and computing the displacement from the scans (104 to 107 degrees in four legs). The rotation was in the URDF (``lidar_zero_yaw``, calibrated with the old firmware), which projected the scans about 172 degrees away from the direction of travel.

* ``/scan`` has 384 samples per revolution (``xiaomi::SAMPLES_PER_REVOLUTION``, 0.9375 degrees) instead of 400. The Delta-2A sends 16 frames of 24 samples per revolution; with 400 bins every frame left one bin empty and the angle of the samples drifted up to 0.9 degrees inside each frame.
* ``/scan`` has ``range_max`` 8 m (``LIDAR_RANGE_MAX_M``) and the distances beyond it are published as invalid: the walls between 6 and 8 m were cut into free rays by the mapping.

* The ``odom`` -> ``base_link`` TF is stamped with the instant of the measurement. ``TF_STAMP_OFFSET_MS`` (140 ms ahead) was removed: the real latency of the TF is 25 ms (100 ms at most), so every pose arrived 140 ms late for the mapping, which smears the map when the robot turns. The ``/scan`` is stamped with the instant of the first measurement of its revolution (ROS convention): with the middle of the revolution, 4% of the scans reached RViz before the TF of their instant. Revolutions longer than 0.4 s (``MAX_REVOLUTION_SECONDS``, while the LIDAR motor speeds up) are not published.

* ``/scan`` lost chunks of the revolution (down to 30 valid points instead of about 220, and several revolutions joined in one). The micro-ROS task took one chunk per loop (a chunk arrives every 12 ms) and its loop is slower while it publishes, so the queue of chunks was always full. The revolution is now assembled in the LIDAR task.
* The WiFi power save is off (``esp_wifi_set_ps(WIFI_PS_NONE)``): the default modem sleep delays every exchange of the reliable micro-ROS streams up to a beacon interval.

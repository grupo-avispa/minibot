^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package minibot_nav
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add ``launch/ekf.launch.py`` and ``params/ekf.yaml``: ``robot_localization`` EKF that fuses ``odom`` and ``imu/data_raw`` into ``odom/corrected``. ``bringup.launch.py`` starts it.
* Use ``odom/corrected`` as ``odom_topic`` of ``bt_navigator`` and ``velocity_smoother``.
* Add ``robot_localization`` as an execution dependency.
* ``ekf.launch.py``: the EKF is a lifecycle node (``LifecycleNode`` with automatic configure and activate, as in ``slam.launch.py``) and its parameters are in ``ekf_params_file``. With ``params_file`` it read the ``nav2.yaml`` of ``bringup.launch.py`` (the launch arguments are global), so it ignored ``ekf.yaml`` and published its own ``odom`` -> ``base_link`` TF.
* ``navigation.launch.py``: ``map_server`` receives ``yaml_filename`` explicitly; it started without a map.
* ``slam.yaml``: ``max_laser_range`` is 8 m and ``min_laser_range`` 0.1 m (the range of the Delta-2A); with 6 m the returns between 6 and 8 m were turned into free rays that erased the walls. ``laser_max_range`` of AMCL is 8 m too.
* ``slam.yaml``: ``transform_timeout`` is 0.5 s now that the firmware stamps the TF with the instant of the measurement (the TF newer than a scan can arrive up to ~0.2 s after it).
* Set ``enable_stamped_cmd_vel: true`` in ``nav2.yaml``: the firmware listens to ``geometry_msgs/TwistStamped`` on ``cmd_vel``, as the latest Nav2 requires.

1.0.0 (15-12-2026)
------------------
* Replace `error_code_names` by `error_code_name_prefixes` in `bt_navigator` (Nav2 Lyrical).
* Rename `nav2.launch.py` to `navigation.launch.py` and the old `navigation.launch.py` to `bringup.launch.py`.
* Add `namespace`, `autostart`, `use_respawn` and `log_level` arguments to the launch files.
* Normalize launch files, package metadata and documentation to the Morphia packages.
* Translate comments and documentation to English.
* Initial version: SLAM Toolbox and Nav2 (AMCL) configuration.

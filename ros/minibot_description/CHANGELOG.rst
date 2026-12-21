^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package minibot_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Remove ``lidar_link``: the LiDAR is a single link, ``laser_link`` (the frame of ``/scan``, as in the Morphia model). Its joint with ``base_link`` is only the position of the sensor (``lidar_xyz``, mostly the height) and has the orientation of the robot. ``lidar_rpy`` and ``lidar_zero_yaw`` were removed from the calibration: the 0 degrees of the sensor do not point to the front of the robot, and the firmware publishes the scan already turned (``LIDAR_FRONT_ANGLE_DEG``). The TF is ``base_link`` -> ``laser_link``.
* Set ``wheel_y`` to 0.110 m: the track measured on the robot is 220 mm, not the 214 mm of the CAD. It is the ``AXIS_LENGTH_M`` of the firmware.

1.0.0 (15-12-2026)
------------------
* Split the model in `minibot.xacro` and `minibot_calibration.xacro`, replacing `minibot.urdf.xacro` and `minibot_cad.yaml` (same resulting URDF).
* Rename `description.launch.py` to `state_publisher.launch.py`.
* Normalize launch files, package metadata and documentation to the Morphia packages.
* Translate comments and documentation to English.
* Initial version: URDF/xacro model with CAD-based frames and real meshes.

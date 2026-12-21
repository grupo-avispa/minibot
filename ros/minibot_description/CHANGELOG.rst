^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package minibot_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Remove ``lidar_link``: the LiDAR is a single link, ``laser_link`` (the frame of ``/scan``, as in the Morphia model), with the position of the sensor and ``lidar_zero_yaw`` in its joint with ``base_link``. The meshes and the inertia are turned back by the same angle. ``lidar_rpy`` was removed from the calibration. The TF is ``base_link`` -> ``laser_link``.
* Set ``lidar_zero_yaw`` to -1.85 rad (it was 1.16): the displacement of the robot computed from the scans while it moved forward and backward points to +106 degrees in the frame of ``/scan``, so the scans were projected about 172 degrees away from the direction of travel. The previous value was calibrated with the old firmware.
* Set ``wheel_y`` to 0.110 m: the track measured on the robot is 220 mm, not the 214 mm of the CAD. It is the ``AXIS_LENGTH_M`` of the firmware.

1.0.0 (15-12-2026)
------------------
* Split the model in `minibot.xacro` and `minibot_calibration.xacro`, replacing `minibot.urdf.xacro` and `minibot_cad.yaml` (same resulting URDF).
* Rename `description.launch.py` to `state_publisher.launch.py`.
* Normalize launch files, package metadata and documentation to the Morphia packages.
* Translate comments and documentation to English.
* Initial version: URDF/xacro model with CAD-based frames and real meshes.

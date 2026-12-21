^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package minibot_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Set ``wheel_y`` to 0.110 m: the track measured on the robot is 220 mm, not the 214 mm of the CAD. It is the ``AXIS_LENGTH_M`` of the firmware.

1.0.0 (15-12-2026)
------------------
* Split the model in `minibot.xacro` and `minibot_calibration.xacro`, replacing `minibot.urdf.xacro` and `minibot_cad.yaml` (same resulting URDF).
* Rename `description.launch.py` to `state_publisher.launch.py`.
* Normalize launch files, package metadata and documentation to the Morphia packages.
* Translate comments and documentation to English.
* Initial version: URDF/xacro model with CAD-based frames and real meshes.

# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
# SPDX-License-Identifier: Apache-2.0

# minibot_drivers: the logic of the Minibot's drivers with no hardware in it: the frames of its
# Delta-2A laser, the odometry of its wheels and the speed control of its motors. The board's code
# (main/real_robot.cpp: UART, pulse counters, PWM) only moves bytes and numbers to and from these,
# and they are tested on a PC (../../test). Plain C++20 on top of micronav's nav library.
idf_component_register(
  SRCS src/delta2a.cpp src/wheel_controller.cpp src/wheel_odometry.cpp
  INCLUDE_DIRS include
  REQUIRES micronav)

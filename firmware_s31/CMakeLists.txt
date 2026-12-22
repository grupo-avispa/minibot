# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
# SPDX-License-Identifier: Apache-2.0

# The firmware of the Minibot for the ESP32-S31: the micronav navigation library fed with the readings
# of the robot's own laser and encoders, and micro-ROS, with native ESP-IDF (idf.py). The Arduino
# firmware of the Minibot is ../firmware.
#
#   tools/setup_microros.sh          # once: micro-ROS, patched for the S31
#   tools/idf.sh build flash monitor # ESP-IDF v6.1 active, no ROS 2 in the shell
#
# micronav is a sibling folder of this repository (../../micronav), or the one that the environment
# variable MICRONAV_DIR names. Its ESP-IDF component is MICRONAV_DIR/components/micronav; nothing of
# micronav is copied here.
cmake_minimum_required(VERSION 3.22)

if(DEFINED ENV{MICRONAV_DIR})
  set(MICRONAV_DIR "$ENV{MICRONAV_DIR}")
else()
  set(MICRONAV_DIR "${CMAKE_CURRENT_LIST_DIR}/../../micronav")
endif()
get_filename_component(MICRONAV_DIR "${MICRONAV_DIR}" ABSOLUTE)
if(NOT EXISTS "${MICRONAV_DIR}/components/micronav/CMakeLists.txt")
  message(FATAL_ERROR "minibot_s31: micronav is not in ${MICRONAV_DIR}. Clone it next to this "
                      "repository or set MICRONAV_DIR")
endif()

# A component that is in a folder that ESP-IDF scans is built whether or not anything requires it,
# so micro-ROS lives in third_party/ and is only added here. ./components (minibot_drivers) is
# scanned by ESP-IDF itself.
set(MICRO_ROS_DIR "${CMAKE_CURRENT_LIST_DIR}/third_party/micro_ros_espidf_component")
if(NOT EXISTS "${MICRO_ROS_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "minibot_s31: micro-ROS is not in ${MICRO_ROS_DIR}. Run tools/setup_microros.sh")
endif()
set(EXTRA_COMPONENT_DIRS "${MICRONAV_DIR}/components" "${MICRO_ROS_DIR}")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(minibot-s31)

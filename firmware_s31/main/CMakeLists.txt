idf_component_register(
  SRCS main.cpp real_robot.cpp robot_state_module.cpp sensor_tap.cpp
  INCLUDE_DIRS "../include"
  REQUIRES micronav micro_ros_espidf_component minibot_drivers
  PRIV_REQUIRES esp_timer esp_netif esp_driver_gpio esp_driver_ledc esp_driver_pcnt
                esp_driver_uart)
# The same as in micronav's component, for the files of this one: rcutils (micro-ROS) defines it
# too late for picolibc if any C header came first.
target_compile_definitions(${COMPONENT_LIB} PRIVATE __STDC_WANT_LIB_EXT1__=1)

# The read-only FAT partition 'maps' (partitions.csv) is built from storage/: the map of the robot.
# micronav's examples/prepare_map.sh puts it there (README.md). `idf.py flash` writes the image
# with the firmware. The robot needs it: without a map the app stops at boot.
set(MINIBOT_STORAGE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../storage")
file(GLOB MINIBOT_STORAGE_MAPS "${MINIBOT_STORAGE_DIR}/maps/*/map.yaml")
if(MINIBOT_STORAGE_MAPS)
  fatfs_create_rawflash_image(maps "${MINIBOT_STORAGE_DIR}" FLASH_IN_PROJECT)
else()
  message(WARNING "minibot_s31: storage/ has no map (run micronav's examples/prepare_map.sh): the "
                  "robot will not start without one")
endif()

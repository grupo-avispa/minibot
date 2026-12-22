# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
# SPDX-License-Identifier: Apache-2.0

# The tests of minibot_drivers on a PC. They need micronav (MICRONAV_DIR, or ../../micronav) for its
# types, and downloads GoogleTest unless GOOGLETEST_DIR names a copy.
#
#   cmake -S test -B build/test && cmake --build build/test -j && ctest --test-dir build/test
cmake_minimum_required(VERSION 3.22)
project(minibot_drivers_test LANGUAGES CXX)

if(DEFINED ENV{MICRONAV_DIR})
  set(MICRONAV_DIR "$ENV{MICRONAV_DIR}")
else()
  set(MICRONAV_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../micronav")
endif()
get_filename_component(MICRONAV_DIR "${MICRONAV_DIR}" ABSOLUTE)

set(MICRONAV_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${MICRONAV_DIR} micronav EXCLUDE_FROM_ALL)

enable_testing()
include(FetchContent)
if(DEFINED ENV{GOOGLETEST_DIR})
  set(FETCHCONTENT_SOURCE_DIR_GOOGLETEST "$ENV{GOOGLETEST_DIR}")
endif()
FetchContent_Declare(googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.18.0
)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

set(DRIVERS "${CMAKE_CURRENT_LIST_DIR}/../components/minibot_drivers")
add_library(minibot_drivers
  ${DRIVERS}/src/delta2a.cpp
  ${DRIVERS}/src/wheel_controller.cpp
  ${DRIVERS}/src/wheel_odometry.cpp)
target_include_directories(minibot_drivers PUBLIC ${DRIVERS}/include)
target_compile_features(minibot_drivers PUBLIC cxx_std_20)
target_compile_options(minibot_drivers PRIVATE -Wall -Wextra -Wpedantic -Wdouble-promotion -Werror)
target_link_libraries(minibot_drivers PUBLIC micronav::nav)

add_executable(test_minibot_drivers
  test_delta2a.cpp
  test_wheel_controller.cpp
  test_wheel_odometry.cpp)
target_link_libraries(test_minibot_drivers PRIVATE minibot_drivers GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(test_minibot_drivers)

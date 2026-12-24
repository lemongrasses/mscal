cmake_minimum_required(VERSION 3.22)

project(mscal
  VERSION 0.2.0
  DESCRIPTION "Multi-sensor calibration workbench (vNext)"
  LANGUAGES C CXX
)
# What comes behind the number, which CMake wants without it: "~rc1" for a candidate, "" for the release itself. The programs,
# the records they write and the Debian package all take MSCAL_VERSION. Debian sorts 0.2.0~rc1 before 0.2.0.
set(MSCAL_VERSION_SUFFIX "~rc1")
set(MSCAL_VERSION "${PROJECT_VERSION}${MSCAL_VERSION_SUFFIX}")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

option(MSCAL_BUILD_GUI   "Build the Qt Widgets GUI (mscal-gui)" ON)
option(MSCAL_BUILD_TESTS "Build unit and end-to-end tests" ON)
option(MSCAL_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(MSCAL_WITH_CERES "Ceres Solver for the optional camera-IMU nonlinear refinement" ON)
# Hardware adapters (ADR-0007): off by default, in CI and in the ARM64 container. Operating a device also
# needs the owner's machine-level hardware policy (docs/devices.md).
option(MSCAL_WITH_PYLON "Basler cameras through the native pylon SDK (gate 1 of 3)" OFF)
option(MSCAL_WITH_ROS2 "Listen to the topics of running ROS 2 camera and IMU drivers (gate 1 of 3)" OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Warnings)
include(Dependencies)

add_subdirectory(src)
add_subdirectory(apps)
include(Packaging)

if(MSCAL_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

message(STATUS "mscal ${MSCAL_VERSION}: GUI=${MSCAL_BUILD_GUI} tests=${MSCAL_BUILD_TESTS} "
               "OpenCV=${OpenCV_VERSION} Qt=${MSCAL_QT_VERSION} Ceres=${MSCAL_HAVE_CERES}")

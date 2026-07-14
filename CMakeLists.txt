#-----------------------------------------------------------------------------
# mscal — Multi-Sensor Calibration Workbench
#
# Phase 1 scaffold (Wave 0a).
#
# This top-level CMakeLists.txt is intentionally small. It only:
#   1. Declares the project and language standard.
#   2. Wires the vcpkg toolchain unless MSCAL_USE_SYSTEM_DEPS is ON.
#   3. Loads cmake/CompileOptions.cmake and cmake/Capabilities.cmake.
#   4. Adds the subdirectories that exist at Wave 0a.
#
# Feature code (canonical types, pipelines, backends) is intentionally NOT
# added here yet; see docs/adr/0001_phase1_architecture.md.
#-----------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22)

# vcpkg toolchain integration. Must run before project().
# If MSCAL_USE_SYSTEM_DEPS is set on the command line or via a preset, we skip
# the vcpkg toolchain so distro packagers can use find_package() directly.
if(NOT DEFINED MSCAL_USE_SYSTEM_DEPS)
  set(MSCAL_USE_SYSTEM_DEPS OFF CACHE BOOL
      "Use system find_package() exclusively; bypass vcpkg." FORCE)
endif()

if(NOT MSCAL_USE_SYSTEM_DEPS)
  if(DEFINED ENV{VCPKG_ROOT} AND NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "$ENV{VCPKG_ROOT}/scripts/buildsystems/vcpkg.cmake"
        CACHE STRING "Vcpkg toolchain file")
  endif()
endif()

project(mscal
  VERSION 0.0.0
  DESCRIPTION "Multi-Sensor Calibration Workbench"
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/Modules")

include(CTest)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/CompileOptions.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/Capabilities.cmake)

option(MSCAL_BUILD_APPS
  "Build the mscal-cli and (when MSCAL_WITH_GUI=ON) mscal-gui apps." ON)

add_subdirectory(core)
add_subdirectory(adapters)
add_subdirectory(targets)
add_subdirectory(backends)
add_subdirectory(calibration)
add_subdirectory(sources)

if(MSCAL_BUILD_APPS)
  add_subdirectory(apps/mscal_cli)
endif()

if(MSCAL_WITH_GUI)
  add_subdirectory(gui)
  if(MSCAL_BUILD_APPS)
    add_subdirectory(apps/mscal_gui)
  endif()
endif()

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

#-----------------------------------------------------------------------------
# Configuration summary
#-----------------------------------------------------------------------------
message(STATUS "")
message(STATUS "mscal configuration summary:")
message(STATUS "  Version              : ${PROJECT_VERSION}")
message(STATUS "  C++ standard         : ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build type           : ${CMAKE_BUILD_TYPE}")
message(STATUS "  MSCAL_USE_SYSTEM_DEPS: ${MSCAL_USE_SYSTEM_DEPS}")
message(STATUS "  MSCAL_BUILD_APPS     : ${MSCAL_BUILD_APPS}")
message(STATUS "  MSCAL_WITH_GUI       : ${MSCAL_WITH_GUI}")
message(STATUS "  MSCAL_WITH_APRILGRID : ${MSCAL_WITH_APRILGRID}")
message(STATUS "  MSCAL_WITH_CERES     : ${MSCAL_WITH_CERES}")
message(STATUS "  MSCAL_WITH_KALIBR_BRIDGE: ${MSCAL_WITH_KALIBR_BRIDGE}")
message(STATUS "  MSCAL_WITH_NATIVE_FILE_DIALOGS: ${MSCAL_WITH_NATIVE_FILE_DIALOGS}")
message(STATUS "  MSCAL_WITH_OPENCV_CAMERA_BACKEND: ${MSCAL_WITH_OPENCV_CAMERA_BACKEND}")
message(STATUS "  Toolchain            : ${CMAKE_TOOLCHAIN_FILE}")
message(STATUS "")

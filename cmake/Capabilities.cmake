#-----------------------------------------------------------------------------
# Capabilities.cmake — capability flags and generated capability header.
#
# Every mscal build flag that gates an optional backend or subsystem MUST be
# declared here, and MUST appear in mscal/capabilities.hpp so C++ code can
# query it without re-implementing the option logic.
#
# The header is regenerated whenever this file or its template change.
#-----------------------------------------------------------------------------

if(MSCAL_CAPABILITIES_INCLUDED)
  return()
endif()
set(MSCAL_CAPABILITIES_INCLUDED TRUE)

option(MSCAL_WITH_GUI            "Build the ImGui GUI workbench."           ON)
option(MSCAL_WITH_APRILGRID      "Build the AprilRobotics-based AprilGrid detector backend." ON)
option(MSCAL_WITH_CERES          "Enable optional Ceres-based backends (Phase 2+)." OFF)
option(MSCAL_WITH_KALIBR_BRIDGE  "Enable optional Kalibr bridge backend (Phase 4)." OFF)
option(MSCAL_WITH_NATIVE_FILE_DIALOGS
  "Enable native file/folder dialogs (NFD-Extended) in the GUI workbench. Only used when MSCAL_WITH_GUI=ON." ON)
option(MSCAL_WITH_OPENCV_CAMERA_BACKEND
  "Build the OpenCV VideoCapture live Camera backend (M8f; generic smoke-test backend, not Basler/PTP)." ON)
option(MSCAL_WITH_SERIAL_IMU_BACKEND
  "Build the POSIX serial (UART) live IMU backend (M8g; speaks the existing canonical CSV grammar over a line-oriented serial stream)." ON)
option(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND
  "Build the Basler pylon production live Camera backend (M8h; requires the proprietary, system-installed pylon SDK). Default OFF; auto-disables with a warning if the SDK is not found." OFF)

# M8h: the Basler backend depends on the proprietary, system-installed pylon
# SDK (not a vcpkg port). When the user asks for it, discover the SDK via its
# vendored CMake package config; if it is absent, auto-disable with a warning
# so configure never hard-fails on a host without pylon. The resolved value
# below is what feeds both the C++ capability macro and the build gating, so
# the capability can never claim a backend that was not actually built.
if(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND)
  find_package(PylonSdk QUIET)
  if(NOT PylonSdk_FOUND)
    message(WARNING
      "MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND=ON but the Basler pylon SDK was "
      "not found (looked under $PYLON_ROOT, $PYLON_DEV_DIR, /opt/pylon). "
      "Disabling the Basler backend for this configuration. Install the pylon "
      "Camera Software Suite and/or source pylon-setup-env.sh, then reconfigure.")
    set(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND OFF CACHE BOOL
      "Build the Basler pylon production live Camera backend (M8h)." FORCE)
  else()
    message(STATUS "mscal: Basler pylon SDK found (version ${PylonSdk_VERSION}); "
      "building the Basler live Camera backend.")
  endif()
endif()

# Convert each option into a 0/1 macro for C++.
foreach(_flag IN ITEMS
  MSCAL_WITH_GUI
  MSCAL_WITH_APRILGRID
  MSCAL_WITH_CERES
  MSCAL_WITH_KALIBR_BRIDGE
  MSCAL_WITH_NATIVE_FILE_DIALOGS
  MSCAL_WITH_OPENCV_CAMERA_BACKEND
  MSCAL_WITH_SERIAL_IMU_BACKEND
  MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND
  MSCAL_USE_SYSTEM_DEPS
)
  if(${_flag})
    set(${_flag}_INT 1)
  else()
    set(${_flag}_INT 0)
  endif()
endforeach()

set(MSCAL_GENERATED_INCLUDE_DIR "${CMAKE_BINARY_DIR}/generated/include")
file(MAKE_DIRECTORY "${MSCAL_GENERATED_INCLUDE_DIR}/mscal")

set(_capabilities_header
  "${MSCAL_GENERATED_INCLUDE_DIR}/mscal/capabilities.hpp")

file(WRITE "${_capabilities_header}.in" "\
// AUTO-GENERATED FROM cmake/Capabilities.cmake. DO NOT EDIT.
//
// This header is the single source of truth for which capabilities are
// compiled into this build of mscal. Any code that needs to behave
// differently based on a build flag MUST include this header and check the
// macros below.

#pragma once

#define MSCAL_WITH_GUI            @MSCAL_WITH_GUI_INT@
#define MSCAL_WITH_APRILGRID      @MSCAL_WITH_APRILGRID_INT@
#define MSCAL_WITH_CERES          @MSCAL_WITH_CERES_INT@
#define MSCAL_WITH_KALIBR_BRIDGE  @MSCAL_WITH_KALIBR_BRIDGE_INT@
#define MSCAL_WITH_NATIVE_FILE_DIALOGS @MSCAL_WITH_NATIVE_FILE_DIALOGS_INT@
#define MSCAL_WITH_OPENCV_CAMERA_BACKEND @MSCAL_WITH_OPENCV_CAMERA_BACKEND_INT@
#define MSCAL_WITH_SERIAL_IMU_BACKEND @MSCAL_WITH_SERIAL_IMU_BACKEND_INT@
#define MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND @MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND_INT@
#define MSCAL_USE_SYSTEM_DEPS     @MSCAL_USE_SYSTEM_DEPS_INT@

#define MSCAL_VERSION_STRING      \"@PROJECT_VERSION@\"
")

configure_file(
  "${_capabilities_header}.in"
  "${_capabilities_header}"
  @ONLY
)
file(REMOVE "${_capabilities_header}.in")

add_library(mscal_capabilities INTERFACE)
add_library(mscal::capabilities ALIAS mscal_capabilities)
target_include_directories(mscal_capabilities INTERFACE
  "${MSCAL_GENERATED_INCLUDE_DIR}"
)

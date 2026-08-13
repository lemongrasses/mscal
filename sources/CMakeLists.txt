# sources/ — live capture source layer (M8b+).
#
# live_common: sensor-specific live Camera / IMU source contracts, the
#   lifecycle state machine, timestamp selection, bounded delivery, and the
#   additive source-manifest model. No hardware access, no recording
#   writers, no GUI.
# live_fakes: deterministic fake Camera / IMU sources implementing the
#   contracts for tests (and, later, capability-gated dev builds). Linked
#   only by tests today; never a real device backend.
#
# Real hardware backends (M8f/M8g) will be added as optional siblings
# behind MSCAL_WITH_* options; nothing here may require a vendor SDK.

add_subdirectory(live_common)
add_subdirectory(live_fakes)
add_subdirectory(live_recording)

# live_opencv: OpenCV VideoCapture live Camera backend (M8f). Gated so a
# build can cleanly omit it; see cmake/Capabilities.cmake.
if(MSCAL_WITH_OPENCV_CAMERA_BACKEND)
  add_subdirectory(live_opencv)
endif()

# live_serial_imu: POSIX serial (UART) live IMU backend (M8g). Gated so a
# build can cleanly omit it; see cmake/Capabilities.cmake. POSIX-only (no
# new vcpkg dependency: termios/unistd are already available everywhere this
# repo builds).
if(MSCAL_WITH_SERIAL_IMU_BACKEND)
  add_subdirectory(live_serial_imu)
endif()

# live_basler_pylon: Basler pylon production live Camera backend (M8h). Gated
# so a build can cleanly omit it; see cmake/Capabilities.cmake, which already
# resolved the proprietary, system-installed pylon SDK (default OFF, and
# auto-disabled with a warning when the SDK is absent). No vcpkg port: pylon
# is discovered via cmake/Modules/FindPylonSdk.cmake.
if(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND)
  add_subdirectory(live_basler_pylon)
endif()

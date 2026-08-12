#-----------------------------------------------------------------------------
# sources/live_serial_imu — Serial (UART) live IMU backend (M8g).
#
# First real ILiveImuSource backend: a POSIX termios serial reader that
# speaks the EXISTING canonical CSV row grammar (imu_csv's header aliases and
# column order) over a line-oriented byte stream, plus a deterministic
# fixture-file transport for hardware-free automated tests -- the IMU-side
# analogue of live_opencv's CAP_IMAGES image-sequence fixture. No new vcpkg
# dependency: POSIX termios/unistd are already available wherever this repo
# builds. Gated by MSCAL_WITH_SERIAL_IMU_BACKEND so a build can cleanly omit
# it (see cmake/Capabilities.cmake); the surrounding sources/CMakeLists.txt
# only adds this subdirectory when the flag is ON.
#-----------------------------------------------------------------------------

add_library(mscal_sources_live_serial_imu STATIC
  src/serial_live_imu_source.cpp
)
add_library(mscal::sources::live_serial_imu ALIAS mscal_sources_live_serial_imu)

target_include_directories(mscal_sources_live_serial_imu
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_serial_imu PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_serial_imu
  PUBLIC  mscal::sources::live_common
  PRIVATE mscal::options
)

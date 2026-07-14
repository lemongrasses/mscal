#-----------------------------------------------------------------------------
# sources/live_fakes — deterministic fake live Camera / IMU sources (M8b).
#
# Test infrastructure implementing the live_common contracts with scripted,
# fully deterministic behavior (stepped production, injected gaps, timestamp
# faults, disconnects, overflow). No hardware, no display, no network.
# Linked by unit tests only in M8b.
#-----------------------------------------------------------------------------

add_library(mscal_sources_live_fakes STATIC
  src/fake_live_camera_source.cpp
  src/fake_live_imu_source.cpp
)
add_library(mscal::sources::live_fakes ALIAS mscal_sources_live_fakes)

target_include_directories(mscal_sources_live_fakes
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_fakes PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_fakes
  PUBLIC  mscal::sources::live_common
  PRIVATE mscal::options
)

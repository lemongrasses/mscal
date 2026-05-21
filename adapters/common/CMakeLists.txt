#-----------------------------------------------------------------------------
# adapters/common — format-neutral IMU dataset adapter abstraction.
#
# Phase 1 M1b: introduces IImuDatasetReader, ImuAdapterRegistry, the
# canonical ImuDataSourceConfig + ImuAdapterMetadata pair, and a
# format-neutral diagnostics builder that every concrete adapter
# (csv today, rosbag1/2/binary tomorrow) funnels through.
#
# This library knows nothing about any particular file format. It depends
# only on mscal_core; concrete adapters depend on it.
#-----------------------------------------------------------------------------

add_library(mscal_adapters_common STATIC
  src/imu_adapter_registry.cpp
  src/imu_diagnostics_builder.cpp
)
add_library(mscal::adapters::common ALIAS mscal_adapters_common)

target_include_directories(mscal_adapters_common
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_common PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_common
  PUBLIC  mscal::core
  PRIVATE mscal::options
)

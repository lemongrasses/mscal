#-----------------------------------------------------------------------------
# adapters/imu_csv — IMU CSV adapter (first concrete IMU adapter).
#
# Depends on:
#   * mscal::core             — canonical types
#   * mscal::adapters::common — IImuDatasetReader, registry, diagnostics
#     builder (M1b refactor: CSV is now one adapter among potentially
#     many, not the implicit dataset model).
#
# The legacy load_imu_csv / load_imu_csv_from_string entry points remain
# for in-tree unit tests; new callers go through the adapter registry.
#-----------------------------------------------------------------------------

add_library(mscal_adapters_imu_csv STATIC
  src/imu_csv_reader.cpp
)
add_library(mscal::adapters::imu_csv ALIAS mscal_adapters_imu_csv)

target_include_directories(mscal_adapters_imu_csv
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_imu_csv PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_imu_csv
  PUBLIC
    mscal::core
    mscal::adapters::common
  PRIVATE
    mscal::options
)

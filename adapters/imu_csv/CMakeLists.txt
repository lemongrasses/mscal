#-----------------------------------------------------------------------------
# adapters/imu_csv — IMU CSV loader (Phase 1 M1).
#
# Depends only on mscal_core and the C++ standard library. No third-party
# image / solver / yaml dependencies.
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
  PUBLIC  mscal::core
  PRIVATE mscal::options
)

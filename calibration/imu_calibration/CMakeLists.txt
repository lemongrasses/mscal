# calibration/imu_calibration — production IMU Allan calibration orchestration.
#
# Depends on mscal_core (canonical types, YAML writers) and the Allan backend.
# Does not depend on any concrete dataset adapter; the CLI loads datasets and
# passes canonical ImuDataset + ImuDiagnostics into this library.

set(MSCAL_IMU_CALIBRATION_SOURCES
  src/imu_calibration_options.cpp
  src/imu_unit_conversions.cpp
  src/imu_quality.cpp
  src/imu_calibration_runner.cpp
  src/imu_artifact_writers.cpp
)

add_library(mscal_imu_calibration STATIC ${MSCAL_IMU_CALIBRATION_SOURCES})
add_library(mscal::calibration::imu_calibration ALIAS mscal_imu_calibration)

target_include_directories(mscal_imu_calibration
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_imu_calibration PUBLIC cxx_std_20)

target_link_libraries(mscal_imu_calibration
  PUBLIC
    mscal::core
    mscal::backend::allan_variance
)

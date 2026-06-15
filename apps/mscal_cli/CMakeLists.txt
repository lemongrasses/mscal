#-----------------------------------------------------------------------------
# apps/mscal_cli/CMakeLists.txt — mscal-cli executable.
#
# Phase 1 M1b: the CLI links the format-neutral adapter library
# (adapters/common) and any concrete adapters it wants to expose. For
# this wave only the CSV adapter is registered; future formats add a
# new library here and a register_xxx_adapter() call in main.cpp.
#-----------------------------------------------------------------------------

find_package(CLI11 CONFIG REQUIRED)

add_executable(mscal_cli
  main.cpp
  camera_calibrate.cpp
  detect_targets_debug.cpp
  select_target_observations.cpp
)
set_target_properties(mscal_cli PROPERTIES
  OUTPUT_NAME "mscal-cli"
)

target_link_libraries(mscal_cli
  PRIVATE
    mscal::core
    mscal::adapters::common
    mscal::adapters::euroc_camera
    mscal::adapters::camera_image_folder
    mscal::adapters::euroc_imu
    mscal::adapters::imu_csv
    mscal::backend::allan_variance
    mscal::backend::opencv_detectors
    mscal::backend::opencv_intrinsics
    mscal::calibration::camera_intrinsics
    mscal::calibration::imu_calibration
    mscal::capabilities
    mscal::options
    CLI11::CLI11
)

if(MSCAL_WITH_APRILGRID)
  target_link_libraries(mscal_cli PRIVATE mscal::backend::apriltag_detector)
endif()

#-----------------------------------------------------------------------------
# backends/opencv_intrinsics — OpenCV camera intrinsics solver (M4b+).
#
# OpenCV is linked only into this target; no OpenCV headers in mscal_core or
# calibration/camera_intrinsics public APIs.
#-----------------------------------------------------------------------------

find_package(OpenCV CONFIG REQUIRED)

add_library(mscal_backend_opencv_intrinsics STATIC
  src/opencv_camera_intrinsics_solver.cpp
  src/opencv_camera_reprojection_report.cpp
)
add_library(mscal::backend::opencv_intrinsics ALIAS mscal_backend_opencv_intrinsics)

target_include_directories(mscal_backend_opencv_intrinsics
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_backend_opencv_intrinsics PUBLIC cxx_std_20)

target_link_libraries(mscal_backend_opencv_intrinsics
  PUBLIC  mscal::core
          mscal::calibration::camera_intrinsics
          opencv_calib3d
          opencv_core
  PRIVATE mscal::options
)

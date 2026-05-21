# calibration/camera_intrinsics — camera intrinsics solver skeleton (M4a).
#
# Defines request/result types, validation, and solver registry. No OpenCV
# dependency in this wave; future backends/opencv_intrinsics will implement
# ICameraIntrinsicsSolver.

add_library(mscal_camera_intrinsics STATIC
  src/camera_intrinsics_validation.cpp
  src/camera_intrinsics_solver_registry.cpp
)
add_library(mscal::calibration::camera_intrinsics ALIAS mscal_camera_intrinsics)

target_include_directories(mscal_camera_intrinsics
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_camera_intrinsics PUBLIC cxx_std_20)

target_link_libraries(mscal_camera_intrinsics
  PUBLIC mscal::core
)

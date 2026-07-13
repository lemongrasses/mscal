#-----------------------------------------------------------------------------
# backends/opencv_detectors — OpenCV calibration-target detectors (M3g+).
#
# OpenCV is linked only into this target; no OpenCV headers in mscal_core or
# backends/target_detection public APIs.
#-----------------------------------------------------------------------------

find_package(OpenCV CONFIG REQUIRED)

add_library(mscal_backend_opencv_detectors STATIC
  src/checkerboard_detector.cpp
  src/image_sharpness.cpp
)
add_library(mscal::backend::opencv_detectors ALIAS mscal_backend_opencv_detectors)

target_include_directories(mscal_backend_opencv_detectors
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_backend_opencv_detectors PUBLIC cxx_std_20)

# OpenCV imported targets are linked PUBLIC so test/CLI consumers resolve the
# same vcpkg static archives (not system libopencv_*.so).
target_link_libraries(mscal_backend_opencv_detectors
  PUBLIC  mscal::core
          mscal::backend::target_detection
          opencv_calib3d
          opencv_imgcodecs
          opencv_imgproc
          opencv_core
  PRIVATE mscal::options
)

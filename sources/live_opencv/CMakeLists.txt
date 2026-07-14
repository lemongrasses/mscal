#-----------------------------------------------------------------------------
# sources/live_opencv — OpenCV VideoCapture live Camera backend (M8f).
#
# First real ILiveCameraSource backend: a generic smoke-test backend (a real
# camera device by index, or a video file/image-sequence path) that
# validates the full live Camera path through the EXISTING M8c recording
# pipeline and image_folder adapter. Not the final Basler/PTP backend: no
# device discovery, no PTP, no hardware trigger, no exposure/gain control.
#
# OpenCV is linked only into this target; no OpenCV headers appear in the
# public header (PIMPL), matching backends/opencv_intrinsics and
# backends/opencv_detectors. Gated by MSCAL_WITH_OPENCV_CAMERA_BACKEND so a
# build can cleanly omit it (see cmake/Capabilities.cmake); the surrounding
# sources/CMakeLists.txt only adds this subdirectory when the flag is ON.
#-----------------------------------------------------------------------------

find_package(OpenCV CONFIG REQUIRED)

add_library(mscal_sources_live_opencv STATIC
  src/opencv_live_camera_source.cpp
)
add_library(mscal::sources::live_opencv ALIAS mscal_sources_live_opencv)

target_include_directories(mscal_sources_live_opencv
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_opencv PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_opencv
  PUBLIC  mscal::sources::live_common
  PRIVATE mscal::options
          opencv_videoio
          opencv_core
)

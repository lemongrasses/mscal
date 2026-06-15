#-----------------------------------------------------------------------------
# backends/apriltag_detector/CMakeLists.txt
#
# This subdirectory is ONLY added when MSCAL_WITH_APRILGRID=ON (see
# backends/CMakeLists.txt). The target uses the AprilRobotics/apriltag
# library (BSD-2) via vcpkg, plus OpenCV for image loading.
#
# Hard constraint: the apriltag dependency target (apriltag::apriltag) and
# OpenCV are PRIVATE here and must never become transitive PUBLIC deps of
# mscal::core. No apriltag/OpenCV types appear in any public header.
#-----------------------------------------------------------------------------

find_package(apriltag CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED)

add_library(mscal_backend_apriltag_detector STATIC
  src/apriltag_aprilgrid_detector.cpp
)
add_library(mscal::backend::apriltag_detector ALIAS mscal_backend_apriltag_detector)

target_include_directories(mscal_backend_apriltag_detector
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_backend_apriltag_detector PUBLIC cxx_std_20)

target_link_libraries(mscal_backend_apriltag_detector
  PUBLIC  mscal::core
          mscal::backend::target_detection
  PRIVATE mscal::options
          apriltag::apriltag
          opencv_imgcodecs
          opencv_imgproc
          opencv_core
)

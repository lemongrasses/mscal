#-----------------------------------------------------------------------------
# backends/target_detection — format-neutral target detector registry (M3f).
#
# Defines ITargetDetector and TargetDetectorRegistry only. Concrete OpenCV /
# AprilTag backends register separately in later milestones. Depends only on
# mscal_core canonical types.
#-----------------------------------------------------------------------------

add_library(mscal_backend_target_detection STATIC
  src/target_detector_registry.cpp
)
add_library(mscal::backend::target_detection ALIAS mscal_backend_target_detection)

target_include_directories(mscal_backend_target_detection
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_backend_target_detection PUBLIC cxx_std_20)

target_link_libraries(mscal_backend_target_detection
  PUBLIC  mscal::core
  PRIVATE mscal::options
)

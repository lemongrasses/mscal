#-----------------------------------------------------------------------------
# backends/target_detection — format-neutral target detector registry (M3f).
#
# Defines ITargetDetector and TargetDetectorRegistry only. Concrete OpenCV /
# AprilTag backends register separately in later milestones. Depends only on
# mscal_core canonical types.
#-----------------------------------------------------------------------------

find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_backend_target_detection STATIC
  src/target_detector_registry.cpp
  src/target_observation_yaml.cpp
  src/target_config_yaml.cpp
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
          ${MSCAL_YAML_CPP_TARGET}
)

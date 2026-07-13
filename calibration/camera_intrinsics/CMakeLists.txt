# calibration/camera_intrinsics — camera intrinsics solver API + YAML reader (M4a+).
#
# Defines request/result types, validation, solver registry, and
# target_observations.yaml reader. No OpenCV dependency.

find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_camera_intrinsics STATIC
  src/camera_intrinsics_validation.cpp
  src/camera_intrinsics_solver_registry.cpp
  src/aprilgrid_object_points.cpp
  src/target_observations_reader.cpp
  src/target_observations_writer.cpp
  src/target_observation_selector.cpp
  src/camera_intrinsics_result_yaml.cpp
  src/camera_intrinsics_quality.cpp
  src/camera_quality_diagnostics.cpp
  src/camera_dataset_preflight.cpp
  src/camera_reprojection_report_yaml.cpp
  src/camera_reprojection_residuals_yaml.cpp
  src/camera_calibration_report_markdown.cpp
)
add_library(mscal::calibration::camera_intrinsics ALIAS mscal_camera_intrinsics)

target_include_directories(mscal_camera_intrinsics
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_camera_intrinsics PUBLIC cxx_std_20)

target_link_libraries(mscal_camera_intrinsics
  PUBLIC  mscal::core
  PRIVATE mscal::options
          ${MSCAL_YAML_CPP_TARGET}
)

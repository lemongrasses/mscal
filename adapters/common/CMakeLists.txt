#-----------------------------------------------------------------------------
# adapters/common — format-neutral dataset adapter abstractions.
#
# M1b: IMU adapter registry + diagnostics builder.
# M3a: camera adapter registry.
# M3d: camera dataset diagnostics builder.
#
# This library knows nothing about any particular file format. It depends
# only on mscal_core; concrete adapters depend on it.
# M3e: camera diagnostics YAML writer (yaml-cpp confined to src/).
#-----------------------------------------------------------------------------

find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_adapters_common STATIC
  src/imu_adapter_registry.cpp
  src/imu_diagnostics_builder.cpp
  src/camera_adapter_registry.cpp
  src/camera_diagnostics_builder.cpp
  src/camera_diagnostics_yaml.cpp
)
add_library(mscal::adapters::common ALIAS mscal_adapters_common)

target_include_directories(mscal_adapters_common
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_common PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_common
  PUBLIC  mscal::core
  PRIVATE mscal::options
          ${MSCAL_YAML_CPP_TARGET}
)

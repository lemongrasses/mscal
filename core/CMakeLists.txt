#-----------------------------------------------------------------------------
# core/CMakeLists.txt — mscal_core canonical types and YAML I/O (Wave 0b).
#
# Public dependency: Eigen3 (MPL2, header-only) for geometry types.
# Internal-only dependency: yaml-cpp (MIT) used in core/src/io/yaml_io.cpp.
#
# The public-header boundary script (scripts/check_core_includes.py) ensures
# no other third-party headers leak into core/include/mscal/.
#-----------------------------------------------------------------------------

find_package(Eigen3 CONFIG QUIET)
if(NOT Eigen3_FOUND)
  find_package(Eigen3 MODULE QUIET)
endif()
if(NOT Eigen3_FOUND)
  # Fall back to a header-only INTERFACE target pointing at the standard
  # Ubuntu/Debian /usr/include/eigen3 location. This keeps the local
  # sanity-mode build working even when CMake's Eigen3 finder is not
  # available (e.g. Ubuntu's libeigen3-dev without the Config module).
  find_path(MSCAL_EIGEN_INCLUDE_DIR Eigen/Core
    PATHS /usr/include/eigen3 /usr/local/include/eigen3
    NO_DEFAULT_PATH)
  if(MSCAL_EIGEN_INCLUDE_DIR)
    add_library(mscal_eigen_fallback INTERFACE)
    target_include_directories(mscal_eigen_fallback SYSTEM INTERFACE
      ${MSCAL_EIGEN_INCLUDE_DIR})
    add_library(Eigen3::Eigen ALIAS mscal_eigen_fallback)
  else()
    message(FATAL_ERROR
      "Eigen3 not found via find_package() and /usr/include/eigen3 missing.")
  endif()
endif()

find_package(yaml-cpp CONFIG REQUIRED)

# yaml-cpp ships its imported target as either yaml-cpp::yaml-cpp (newer
# versions / vcpkg) or yaml-cpp (older Ubuntu packages). Normalise that.
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

set(MSCAL_CORE_SOURCES
  src/io/yaml_io.cpp
  src/io/path_utils.cpp
  src/calibration/capability_registry.cpp
)

add_library(mscal_core STATIC ${MSCAL_CORE_SOURCES})
add_library(mscal::core ALIAS mscal_core)

target_include_directories(mscal_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_core PUBLIC cxx_std_20)

target_link_libraries(mscal_core
  PUBLIC
    mscal::capabilities
    Eigen3::Eigen
  PRIVATE
    mscal::options
    ${MSCAL_YAML_CPP_TARGET}
)

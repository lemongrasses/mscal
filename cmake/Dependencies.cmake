# Third-party dependencies.
#
# Policy: use the system package when present (Ubuntu 22.04 / JetPack 6 apt),
# otherwise fetch a pinned release. Fetched sources can be pre-seeded for
# offline builds with -DFETCHCONTENT_SOURCE_DIR_<NAME>=<path>.
include(FetchContent)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)  # extracted files get extraction-time timestamps
endif()

find_package(Threads REQUIRED)
find_package(OpenCV 4.2 REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

# nlohmann/json (MIT). 3.11+ for NLOHMANN_DEFINE_TYPE_*_WITH_DEFAULT
# (Ubuntu 22.04 ships 3.10.5, so it is fetched there).
find_package(nlohmann_json 3.11 CONFIG QUIET)
if(NOT nlohmann_json_FOUND)
  FetchContent_Declare(nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
  set(JSON_BuildTests OFF CACHE INTERNAL "")
  FetchContent_MakeAvailable(nlohmann_json)
endif()

# CLI11 (BSD-3)
find_package(CLI11 CONFIG QUIET)
if(NOT CLI11_FOUND)
  FetchContent_Declare(cli11
    URL https://github.com/CLIUtils/CLI11/archive/refs/tags/v2.3.2.tar.gz)
  FetchContent_MakeAvailable(cli11)
endif()

# AprilRobotics apriltag (BSD-2), used for AprilGrid detection.
find_package(apriltag CONFIG QUIET)
if(NOT apriltag_FOUND)
  FetchContent_Declare(apriltag
    URL https://github.com/AprilRobotics/apriltag/archive/refs/tags/v3.4.3.tar.gz)
  set(BUILD_PYTHON_WRAPPER OFF CACHE BOOL "" FORCE)
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_SHARED_LIBS_SAVED ${BUILD_SHARED_LIBS})
  set(BUILD_SHARED_LIBS OFF)
  FetchContent_MakeAvailable(apriltag)
  set(BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS_SAVED})
  if(NOT TARGET apriltag::apriltag)
    add_library(apriltag::apriltag ALIAS apriltag)
  endif()
endif()

# Ceres Solver (BSD-3): optional camera-IMU nonlinear refinement. Fetched build: Eigen only (no glog,
# gflags, SuiteSparse, LAPACK or CUDA). The code works with Ceres 2.0 (Ubuntu 22.04 apt) and 2.2.
set(MSCAL_HAVE_CERES OFF)
if(MSCAL_WITH_CERES)
  find_package(Ceres 2.0 CONFIG QUIET)
  if(NOT Ceres_FOUND)
    FetchContent_Declare(ceres
      URL https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.2.0.tar.gz
      URL_HASH SHA256=12efacfadbfdc1bbfa203c236e96f4d3c210bed96994288b3ff0c8e7c6f350d4)
    set(MSCAL_SAVED_BUILD_TESTING ${BUILD_TESTING})
    foreach(opt GFLAGS SUITESPARSE LAPACK USE_CUDA SCHUR_SPECIALIZATIONS BUILD_TESTING BUILD_EXAMPLES
                BUILD_BENCHMARKS BUILD_DOCUMENTATION PROVIDE_UNINSTALL_TARGET EXPORT_BUILD_DIR)
      set(${opt} OFF)
    endforeach()
    set(MINIGLOG ON)
    set(MINIGLOG_MAX_LOG_LEVEL -1)  # no VLOG output from the solver
    set(EIGENSPARSE ON)
    set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)  # options above win over Ceres's option() defaults
    FetchContent_MakeAvailable(ceres)
    set(BUILD_TESTING ${MSCAL_SAVED_BUILD_TESTING})
    if(NOT TARGET Ceres::ceres)
      add_library(Ceres::ceres ALIAS ceres)
    endif()
    # Ceres headers are third-party: no warnings from them in -Werror builds.
    get_target_property(_ceres_inc ceres INTERFACE_INCLUDE_DIRECTORIES)
    set_target_properties(ceres PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_ceres_inc}")
  endif()
  set(MSCAL_HAVE_CERES ON)
endif()

if(MSCAL_BUILD_TESTS)
  find_package(GTest 1.10 CONFIG QUIET)
  if(NOT GTest_FOUND)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
  endif()
endif()

set(MSCAL_QT_VERSION "none")
if(MSCAL_BUILD_GUI)
  # Qt 5.15 is what the Jetson ships; Qt 6 also works.
  find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
  find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets Concurrent)
  set(MSCAL_QT_VERSION ${QT_VERSION})
endif()

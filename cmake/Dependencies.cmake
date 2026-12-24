# Third-party dependencies.
#
# Policy: use the system package when present (Ubuntu 22.04 / JetPack 6 apt),
# otherwise fetch a pinned release, checked by its sha256. Fetched sources can be
# pre-seeded for offline builds with -DFETCHCONTENT_SOURCE_DIR_<NAME>=<path>.
# GitHub makes the archive/refs/tags files itself: if one no longer has its sha256,
# compare what is in it with the old one before taking the new value.
# A dead connection is given up: after 30 s without a byte, or after 120 s in all where that does not count (while the
# connection is set up). Without these limits it took 15 min. scripts/cmake_configure.sh then tries again.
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
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
    INACTIVITY_TIMEOUT 30 TIMEOUT 120)
  set(JSON_BuildTests OFF CACHE INTERNAL "")
  FetchContent_MakeAvailable(nlohmann_json)
endif()

# CLI11 (BSD-3). 2.4.2 is the first one tried here that CMake 4 configures and that reads our command lines as 2.3.2
# did. Not 2.6.2 or 2.7.2: they read the number "1,5" as 15 without a word (tests/e2e/test_device_system.py).
# Its sha256 is also the one in the Bazel central registry.
find_package(CLI11 CONFIG QUIET)
if(NOT CLI11_FOUND)
  FetchContent_Declare(cli11
    URL https://github.com/CLIUtils/CLI11/archive/refs/tags/v2.4.2.tar.gz
    URL_HASH SHA256=f2d893a65c3b1324c50d4e682c0cdc021dd0477ae2c048544f39eed6654b699a
    INACTIVITY_TIMEOUT 30 TIMEOUT 120)
  FetchContent_MakeAvailable(cli11)
endif()

# AprilRobotics apriltag (BSD-2), used for AprilGrid detection.
# Its sha256 rests on our own copies only: the same in 27, downloaded from 2026-10-22 to 2026-12-24;
# no public listing of it was found.
find_package(apriltag CONFIG QUIET)
if(NOT apriltag_FOUND)
  FetchContent_Declare(apriltag
    URL https://github.com/AprilRobotics/apriltag/archive/refs/tags/v3.4.3.tar.gz
    URL_HASH SHA256=a5f890a1406469fde4dabf92042072cac68b38db9b4aaf78316aca7c5fc2c9d8
    INACTIVITY_TIMEOUT 30 TIMEOUT 120)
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
      URL_HASH SHA256=12efacfadbfdc1bbfa203c236e96f4d3c210bed96994288b3ff0c8e7c6f350d4
      INACTIVITY_TIMEOUT 30 TIMEOUT 120)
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
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
      URL_HASH SHA256=8ad598c73ad796e0d8280b082cebd82a630d73e73cd3c70057938a6501bba5d7
      INACTIVITY_TIMEOUT 30 TIMEOUT 120)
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

#-----------------------------------------------------------------------------
# backends/allan_variance — MATLAB-compatible IMU Allan-variance backend.
#
# Phase 1 M2a: replaces the Wave-0a placeholder with the real
# implementation. Reproduces AllanVar.m + ErrorModel.m algorithm:
#   * overlapping Allan deviation from the integrated signal,
#   * log-spaced ceil-unique cluster-size schedule,
#   * mean-dt sampling-interval estimation,
#   * N (slope -1/2), K (+1/2), B (slope 0 with scfB) noise fits.
#
# Depends only on mscal_core canonical types — no MATLAB, no Ceres, no
# OpenCV, no adapter dependency. CLI + tests pull in the public headers
# via mscal::backend::allan_variance.
#-----------------------------------------------------------------------------

add_library(mscal_backend_allan_variance STATIC
  src/allan_deviation.cpp
  src/allan_noise_fit.cpp
  src/imu_allan.cpp
)
add_library(mscal::backend::allan_variance ALIAS mscal_backend_allan_variance)

target_include_directories(mscal_backend_allan_variance
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_backend_allan_variance PUBLIC cxx_std_20)

target_link_libraries(mscal_backend_allan_variance
  PUBLIC  mscal::core
  PRIVATE mscal::options
)

#-----------------------------------------------------------------------------
# FindApriltag.cmake — locate the AprilRobotics apriltag library (BSD-2).
#
# Phase 1 (Wave 0a) stub: this module is intentionally minimal and only
# implements the vcpkg-installed path. The submodule fallback under
# third_party/apriltag is documented for M5a but is not wired here yet.
#
# Provides:
#   - Target: mscal::apriltag_dep (INTERFACE, internal to the apriltag backend)
#   - Variable: Apriltag_FOUND
#
# This target is intentionally NOT a public dependency of mscal_core. Only
# backends/apriltag_detector may link it.
#-----------------------------------------------------------------------------

if(TARGET mscal::apriltag_dep)
  set(Apriltag_FOUND TRUE)
  return()
endif()

# vcpkg ships apriltag with CONFIG mode. Try that first.
find_package(apriltag CONFIG QUIET)

if(apriltag_FOUND OR TARGET apriltag::apriltag)
  add_library(mscal_apriltag_dep INTERFACE)
  add_library(mscal::apriltag_dep ALIAS mscal_apriltag_dep)
  if(TARGET apriltag::apriltag)
    target_link_libraries(mscal_apriltag_dep INTERFACE apriltag::apriltag)
  elseif(TARGET apriltag)
    target_link_libraries(mscal_apriltag_dep INTERFACE apriltag)
  endif()
  set(Apriltag_FOUND TRUE)
  return()
endif()

# Submodule fallback under third_party/apriltag will be wired in M5a.
# For Wave 0a we just report not-found; consumers must check the variable.
set(Apriltag_FOUND FALSE)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(Apriltag
  REQUIRED_VARS Apriltag_FOUND
  REASON_FAILURE_MESSAGE
    "AprilRobotics apriltag not found. Install via vcpkg (manifest feature 'aprilgrid') or vendor under third_party/apriltag (M5a)."
)

#-----------------------------------------------------------------------------
# backends/apriltag_detector/CMakeLists.txt
#
# This subdirectory is ONLY added when MSCAL_WITH_APRILGRID=ON (see
# backends/CMakeLists.txt). The target uses the AprilRobotics/apriltag
# library (BSD-2) via vcpkg or a future submodule fallback.
#
# Wave 0a: placeholder only. No apriltag.h include yet. The real detector and
# its register_apriltag_detectors() entry point arrive in M5a.
#
# Hard constraint: the apriltag dependency target (mscal::apriltag_dep) is
# PRIVATE here and must never become a transitive PUBLIC dep of mscal::core.
#-----------------------------------------------------------------------------

add_library(mscal_backend_apriltag_detector STATIC placeholder.cpp)
add_library(mscal::backend::apriltag_detector ALIAS mscal_backend_apriltag_detector)
target_link_libraries(mscal_backend_apriltag_detector PUBLIC mscal::core PRIVATE mscal::options)

# The apriltag dependency itself is wired in M5a via Modules/FindApriltag.cmake.
# For Wave 0a we deliberately do NOT call find_package(apriltag) so the
# headless-ci preset can succeed even before the vcpkg apriltag port is
# actually fetched.

#-----------------------------------------------------------------------------
# backends/CMakeLists.txt — capability-gated backend library aggregator.
#
# Always-on backends are added unconditionally. Capability-gated backends are
# only added when their MSCAL_WITH_* flag is set. This is the choke point that
# enforces "no silent fallback": if MSCAL_WITH_APRILGRID=OFF, the apriltag
# detector target does not exist and any code requesting it gets a clear
# linker / runtime failure rather than a quietly missing detector.
#-----------------------------------------------------------------------------

add_subdirectory(allan_variance)
add_subdirectory(target_detection)
add_subdirectory(opencv_intrinsics)
add_subdirectory(opencv_detectors)

if(MSCAL_WITH_APRILGRID)
  add_subdirectory(apriltag_detector)
endif()

if(MSCAL_WITH_KALIBR_BRIDGE)
  add_subdirectory(kalibr_bridge)
endif()

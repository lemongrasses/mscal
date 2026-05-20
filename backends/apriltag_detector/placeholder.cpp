// Wave 0a placeholder. AprilGrid detector arrives in M5a:
//   - link AprilRobotics/apriltag (BSD-2) via mscal::apriltag_dep (PRIVATE).
//   - expose register_apriltag_detectors(TargetDetectorFactory&) only.
//   - no apriltag types in any public header.
//   - if MSCAL_WITH_APRILGRID=OFF, AprilGrid requests must fail with
//     aprilgrid_detector_unavailable (no silent fallback).
namespace mscal::backend::apriltag_detector { inline void wave0a_anchor() noexcept {} }

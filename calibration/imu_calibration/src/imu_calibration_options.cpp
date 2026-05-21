#include "mscal/calibration/imu_calibration/imu_calibration_options.hpp"

namespace mscal::calibration::imu_calibration {

ImuQualityProfile parse_quality_profile(const std::string& s) noexcept {
  if (s == "relaxed" || s == "relaxed_sample_validation") {
    return ImuQualityProfile::Relaxed;
  }
  return ImuQualityProfile::Default;
}

const char* quality_profile_name(ImuQualityProfile p) noexcept {
  switch (p) {
    case ImuQualityProfile::Relaxed:
      return "relaxed";
    case ImuQualityProfile::Default:
      return "default";
  }
  return "default";
}

}  // namespace mscal::calibration::imu_calibration

// ImuCalibrationOptions — knobs for the production imu-calibrate workflow.

#pragma once

#include <cstddef>
#include <string>

namespace mscal::calibration::imu_calibration {

enum class ImuQualityProfile {
  Default,
  Relaxed,
};

// Parse CLI profile string. Returns Default for unknown values.
ImuQualityProfile parse_quality_profile(const std::string& s) noexcept;

const char* quality_profile_name(ImuQualityProfile p) noexcept;

struct ImuCalibrationOptions {
  std::string run_id;
  std::string input_path;
  std::string sensor_id{"imu0"};
  ImuQualityProfile profile{ImuQualityProfile::Default};

  std::size_t allan_max_num_m{100};
  bool        matlab_compatible{true};
};

}  // namespace mscal::calibration::imu_calibration

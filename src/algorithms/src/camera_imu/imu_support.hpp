#pragma once

// How far the IMU data supports a motion-based solution (known issue KI-11): shared by camera_imu_rotation,
// camera_imu and lidar_imu. A pair of frames (or scans) with an IMU gap between them takes no part in the
// solution, because the gyro mean across a gap is a straight line, not the motion. What is left has to meet the
// same minimum of pairs and the same checks (excitation, halves, residuals) as a recording without loss, and to
// be at least half of it: with 2 to 85 % of the samples removed from two recordings, every result that met the
// other checks was accurate down to a share of 0.53; at 0.49 one was not (docs/evidence/imu_loss.md). The share
// of samples says nothing: half of them lost evenly changes the result by less than its repeatability.

#include <functional>
#include <string>
#include <vector>

#include "lever_arm.hpp"
#include "mscal/algorithms/algorithm.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {

// Error when the stream cannot be used at all: no absolute times, too short, times that do not increase, or
// samples always farther apart than data::kImuGapS. `with`: what it is aligned with ("the camera").
Status check_imu(const data::ImuColumns& imu, const std::string& with);

// "; caution: ..." with the loss in words, for a run's message; "" when nothing was lost.
std::string loss_suffix(const data::ImuColumns& imu);

// The share of the motion the IMU measured: consecutive pairs of posed frames (or registered scans) inside the
// IMU's time span, and those of them with an IMU gap between the two. The runs, the check and the capture windows
// count with this one, so that they cannot disagree on what counts.
struct PairSupport {
  std::size_t pairs = 0, with_gap = 0;
  // Counts the pair at IMU times a < b; false when it takes no part: outside the IMU's time span, or with a gap.
  bool add(const GyroSeries& gyro, double a, double b);
  double share() const { return pairs > 0 ? 1.0 - static_cast<double>(with_gap) / static_cast<double>(pairs) : 0.0; }
};

// Diagnostics key: samples, unusable_rows, missing_samples, missing_ratio, nominal_interval_s,
// longest_interval_s, gaps, and the frame or scan pairs inside the IMU's time span with those a gap took.
constexpr const char* kImuSupportKey = "imu_support";
Json imu_support(const data::ImuColumns& imu, const std::vector<CameraRate>& pairs, const GyroSeries& gyro, double shift_s);

// Error when fewer than 50 pairs on that record have IMU data without a gap. `what`: "frame pairs" / "scan pairs".
Status enough_pairs(const Json& support, const std::string& what);

// The Required check imu_support on that record. A run without it predates the rule: skipped, run it again.
CheckSpec imu_support_spec();
void push_imu_support(const AlgorithmInfo& info, const model::Run& run, const Json& thresholds,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out);

// Advisory lever_arm_support: the same share for the lever arm, which needs about 1 s (2 x window_s) without a gap at a
// time. Short gaps that come often leave nearly all pairs and few of these windows. Decides nothing; the evidence and
// what a deciding limit would refuse are in docs/evidence/imu_loss.md.
CheckSpec lever_arm_support_spec();
void push_lever_arm_support(const AlgorithmInfo& info, const model::Run& run, const Json& thresholds,
                            const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out);

}  // namespace mscal::algorithms::camera_imu

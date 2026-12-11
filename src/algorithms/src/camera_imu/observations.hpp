#pragma once

// Shared input stage of the camera-IMU algorithms: bound intrinsics, the camera and IMU streams
// of the task's sensors, target poses per frame (PnP with the Active intrinsics) and IMU samples
// on the IMU clock.

#include <functional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera_intrinsics/camera_intrinsics.hpp"
#include "lever_arm.hpp"
#include "mscal/algorithms/algorithm.hpp"
#include "rotation_offset.hpp"

namespace mscal::algorithms::camera_imu {

struct Settings {
  targets::TargetConfig target;
  double max_shift_s = 0.1;
  int max_detect_frames = 0;
  int threads = 0;
  double max_gap_factor = 1.6;
  double max_view_rms_px = 3.0;
  double window_s = 0.5;  // camera_imu only: pose spacing of the pre-integration triples
  bool refine_ceres = false;  // camera_imu only: refine = ceres (nonlinear batch refinement)
  double intrinsics_area_px = 0;  // declared area of use of the intrinsics [px]; 0 = none declared
};

// Area of use of the bound intrinsics (benchmark_plan.md addendum 3): corners beyond `radius_px` from the
// principal point are left out before the target pose is solved.
struct AreaOfUse {
  // "validated": from the intrinsics' acceptance validation; "validated, narrowed by the task": that,
  // reduced by intrinsics_area_px; "declared": only intrinsics_area_px (never validated); "none".
  std::string source = "none";
  double radius_px = 0;  // 0 with source "none"
  double cx = 0, cy = 0;
};
// The area applied to a run from its intrinsics binding and settings.
AreaOfUse area_of_use(const model::InputBinding& intrinsics, const camera_intrinsics::CameraModel& cam, const Settings& s);
// Diagnostics key the algorithms write and the validators read.
constexpr const char* kAreaKey = "intrinsics_area_of_use";
// " (the intrinsics' area of use left out N of M posed views)" when it did, else empty: appended to messages
// of runs that fail a minimum after the exclusion.
std::string area_note(const Json& diagnostics);
// The two area checks (Required intrinsics_area_of_use, Advisory area_views_retained) of a validator.
void push_area_checks(const AlgorithmInfo& info, const model::Run& run, const Json& thresholds,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out);
// Their specs, appended to each camera-IMU algorithm's check list.
std::vector<CheckSpec> area_check_specs();
// The intrinsics_area_px setting spec.
SettingSpec area_setting_spec();

// `algorithm` names the caller in messages.
Result<Settings> parse_settings(const Json& j, const std::string& algorithm);

struct Observations {
  camera_intrinsics::CameraModel cam;
  std::string cam_dataset, cam_stream, imu_dataset, imu_stream;
  targets::TargetConfig target;  // resolved
  Json probe;                    // AprilGrid probe, if any
  std::size_t frames = 0, rejected_poses = 0;
  double frame_dt = 0;           // median camera frame interval [s]
  std::vector<PoseSample> poses;  // camera time, seconds from the IMU stream origin
  std::vector<camera_intrinsics::View> views;  // the target corners behind each pose (same order)
  std::vector<ImuSample> imu;     // IMU time, same origin (accel zero unless requested)
  std::vector<double> gyro_t;
  std::vector<cv::Vec3d> gyro_w;
};

// Fills diagnostics (frames, frames_posed, poses_rejected_reprojection) into `diagnostics`.
// Errors carry the message for a failed run; "run.cancelled" when cancelled.
Result<Observations> observe(const RunContext& ctx, const Settings& s, bool with_accel, Json& diagnostics);

Json mat_json(const cv::Matx33d& R);

}  // namespace mscal::algorithms::camera_imu

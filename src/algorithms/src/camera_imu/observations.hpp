#pragma once

// Shared input stage of the camera-IMU algorithms: bound intrinsics, the camera and IMU streams
// of the task's sensors, target poses per frame (PnP with the Active intrinsics) and IMU samples
// on the IMU clock.

#include <array>
#include <functional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "area_of_use.hpp"
#include "camera_intrinsics/camera_intrinsics.hpp"
#include "imu_support.hpp"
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
  bool leave_out_beyond_6_sigma = false;  // camera_imu.gyro_attitude only
  bool own_times = true;      // stream_times = auto: each stream by its own clock where that runs; arrival: never
  double intrinsics_area_px = 0;  // declared area of use of the intrinsics [px]; 0 = none declared
};

// Area of use of the bound intrinsics (benchmark_plan.md addendum 3), shared with lidar_camera (area_of_use.hpp).
using area::AreaOfUse;
using area::area_check_specs;
using area::area_note;
using area::area_setting_spec;
using area::kAreaKey;
using area::push_area_checks;
// The area applied to a run from its intrinsics binding and settings.
AreaOfUse area_of_use(const model::InputBinding& intrinsics, const camera_intrinsics::CameraModel& cam, const Settings& s);

// Which clock timed the camera and the IMU (data::StreamClock with dataset_id, stream, sensor), in the diagnostics.
constexpr const char* kStreamTimesKey = "stream_times";
algorithms::SettingSpec stream_times_setting_spec();

// `algorithm` names the caller in messages.
Result<Settings> parse_settings(const Json& j, const std::string& algorithm);

// The pose of the target in one picture, as the runs take it: from the corners inside the area of use, at least 12, with a
// reprojection error up to `max_rms_px`. The page counts with this one too, so that they cannot disagree.
struct TargetPose {
  enum class Outcome { FewCorners, Unsolved, BadFit, Posed } outcome = Outcome::FewCorners;
  std::size_t corners_beyond = 0;  // outside the area
  camera_intrinsics::View view;
  PoseSample pose;                 // without its time
};
TargetPose target_pose(const camera_intrinsics::CameraModel& cam, const targets::TargetConfig& target, const std::vector<int>& ids,
                       const std::vector<std::array<double, 2>>& image_points, const AreaOfUse& area, double max_rms_px);

struct Observations {
  camera_intrinsics::CameraModel cam;
  std::string cam_dataset, cam_stream, imu_dataset, imu_stream;
  targets::TargetConfig target;  // resolved
  Json probe;                    // AprilGrid probe, if any
  std::size_t frames = 0, rejected_poses = 0;
  std::size_t no_pose = 0;       // pictures with enough corners, which do not fix a pose (KI-41)
  double frame_dt = 0;           // median camera frame interval [s]
  std::vector<PoseSample> poses;  // camera time, seconds from the IMU stream origin
  std::vector<camera_intrinsics::View> views;  // the target corners behind each pose (same order)
  std::vector<ImuSample> imu;     // IMU time, same origin (accel zero unless requested)
  data::ImuColumns imu_columns;   // the samples' timing and losses (no columns), for imu_support and the message
  std::vector<double> gyro_t;
  std::vector<cv::Vec3d> gyro_w;
};

// Fills diagnostics (stream_times, frames, frames_posed, poses_rejected_reprojection) into `diagnostics`.
// Errors carry the message for a failed run; "run.cancelled" when cancelled.
Result<Observations> observe(const RunContext& ctx, const Settings& s, bool with_accel, Json& diagnostics);

// The start of the full algorithms: time shift, rotation and gyro bias from the turning speeds of camera and gyro, picture
// pair by picture pair. Fills camera_rate_pairs and imu_support into `diagnostics`; errors carry the message for a failed run.
struct RateStart {
  GyroSeries gyro;
  std::vector<CameraRate> rates;
  ShiftEstimate shift;
  RotationEstimate rotation;
};
Result<RateStart> start_from_rates(const RunContext& ctx, const Settings& s, const Observations& obs, Json& diagnostics);

// "; 1 picture left out: ..." for a run's message, also a failed one; "" when every picture with enough corners got a pose.
std::string no_pose_suffix(const Observations& obs);

// "; timed: ..." for a run's message; "" when there was nothing to choose.
std::string times_suffix(const Json& diagnostics);

Json mat_json(const cv::Matx33d& R);

}  // namespace mscal::algorithms::camera_imu

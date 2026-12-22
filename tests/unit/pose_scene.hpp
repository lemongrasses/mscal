#pragma once

// A known mounting that nothing symmetric can stand in for: another offset on each axis, and axes that go round
// (x -> y -> z -> x) with a tilt of 5 degrees. The inverse, a transpose or two axes swapped all give other answers.
//
//   the sensor in the axes of the IMU (or, LiDAR + camera, of the LiDAR):  at (0.10, -0.25, 0.40) m;  its x along +y, its y nearly along +z, its z nearly along +x
//
// A result holds the opposite, p_sensor = R p_imu + t: the rows of R are the sensor's axes in the IMU's, t = -R * offset.

#include <array>
#include <cmath>
#include <string>

#include "mscal/model/records.hpp"

namespace mscal::testing {

inline constexpr std::array<double, 3> kPoseOffset{0.10, -0.25, 0.40};

inline model::Json stored_pose() {
  const double c = std::cos(5 * M_PI / 180), s = std::sin(5 * M_PI / 180);
  const double R[3][3] = {{0, 1, 0}, {s, 0, c}, {c, 0, -s}};
  model::Json rows = model::Json::array(), t = model::Json::array();
  for (const auto& r : R) {
    rows.push_back({r[0], r[1], r[2]});
    t.push_back(-(r[0] * kPoseOffset[0] + r[1] * kPoseOffset[1] + r[2] * kPoseOffset[2]));
  }
  return {{"rotation", rows}, {"translation", t}};
}

inline model::Run pose_run(const std::string& kind) {
  model::Run r;
  r.kind = kind;
  r.algorithm_id = kind == "camera_imu" ? "camera_imu.accel_lever_arm" : kind == "lidar_imu" ? "lidar_imu.odometry_alignment" : "lidar_camera.target_planes";
  r.status = model::RunStatus::Succeeded;
  r.result = {{kind.rfind("camera_imu", 0) == 0 ? "T_cam_imu" : kind == "lidar_imu" ? "T_lidar_imu" : "T_cam_lidar", stored_pose()}};
  if (kind == "camera_imu_rotation") r.algorithm_id = "camera_imu_rotation.gyro_alignment", r.result["T_cam_imu"]["translation"] = nullptr;
  return r;
}

inline model::Validation pose_validation(model::Outcome outcome, model::CheckStatus lever_arm = model::CheckStatus::Passed) {
  model::Validation v;
  v.mode = model::ValidationMode::Acceptance;
  v.outcome = outcome;
  model::CheckResult c;
  c.id = "lever_arm_support", c.check_class = model::CheckClass::Advisory, c.status = lever_arm;
  if (lever_arm == model::CheckStatus::Failed) c.reason = "the lever arm used 4 of 10 windows";
  v.checks = {c};
  return v;
}

inline const char* const kPoseWhere = " sits 10.0 cm towards +x, 25.0 cm towards −y and 40.0 cm towards +z from the ";

}  // namespace mscal::testing

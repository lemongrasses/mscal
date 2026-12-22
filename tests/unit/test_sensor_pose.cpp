// Where a sensor sits, from a result with a known answer (synthetic): which transform the result holds, and that it is
// turned around exactly once.

#include <gtest/gtest.h>

#include "mscal/engine/collect.hpp"
#include "mscal/engine/sensor_pose.hpp"
#include "pose_scene.hpp"

namespace mscal::engine {
namespace {

using mscal::testing::kPoseOffset;
using mscal::testing::pose_run;
using mscal::testing::pose_validation;
using model::CheckStatus;
using model::Outcome;

const model::Validation kPassed = pose_validation(Outcome::Passed);

TEST(SensorPose, TheKnownMountingComesBack) {
  for (const std::string kind : {"camera_imu", "lidar_imu", "lidar_camera"}) {
    SCOPED_TRACE(kind);
    const auto p = sensor_pose(pose_run(kind), &kPassed, false);
    ASSERT_TRUE(p.has_value());
    ASSERT_TRUE(p->has_position);
    for (std::size_t i = 0; i < 3; ++i) EXPECT_NEAR(p->offset_m[i], kPoseOffset[i], 1e-12) << i;
    const double c = std::cos(5 * M_PI / 180), s = std::sin(5 * M_PI / 180);
    const std::array<std::array<double, 3>, 3> axes{{{0, 1, 0}, {s, 0, c}, {c, 0, -s}}};
    for (std::size_t a = 0; a < 3; ++a) {
      for (std::size_t i = 0; i < 3; ++i) EXPECT_NEAR(p->axes[a].direction[i], axes[a][i], 1e-12) << a << i;
    }
    EXPECT_EQ(p->axes[0].nearest, "+y");
    EXPECT_NEAR(p->axes[0].off_deg, 0, 1e-6);
    EXPECT_EQ(p->axes[1].nearest, "+z");
    EXPECT_NEAR(p->axes[1].off_deg, 5, 1e-6);
    EXPECT_EQ(p->axes[2].nearest, "+x");
    EXPECT_NEAR(p->axes[2].off_deg, 5, 1e-6);
    EXPECT_EQ(p->numbers.at(0), "Position of the " + p->sensor + " in the " + p->reference + "'s axes: x +10.0 cm, y −25.0 cm, z +40.0 cm (distance 48.2 cm)");
  }
}

TEST(SensorPose, TheSentenceSaysTheSame) {
  EXPECT_EQ(sensor_pose(pose_run("camera_imu"), &kPassed, false)->sentence,
            "In the IMU's axes, the camera sits 10.0 cm towards +x, 25.0 cm towards −y and 40.0 cm towards +z from the IMU. It looks along "
            "the IMU's +x (5.0° off); the top of its picture points along the IMU's −z (5.0° off).");
  EXPECT_EQ(sensor_pose(pose_run("lidar_imu"), &kPassed, true)->sentence,
            "As a candidate: in the IMU's axes, the LiDAR sits 10.0 cm towards +x, 25.0 cm towards −y and 40.0 cm towards +z from the IMU. "
            "Its x axis points along the IMU's +y (0.0° off), its z axis along the IMU's +x (5.0° off).");
  EXPECT_EQ(sensor_pose(pose_run("lidar_camera"), &kPassed, true)->sentence,
            "As a candidate: in the LiDAR's axes, the camera sits 10.0 cm towards +x, 25.0 cm towards −y and 40.0 cm towards +z from the LiDAR. "
            "It looks along the LiDAR's +x (5.0° off); the top of its picture points along the LiDAR's −z (5.0° off).");
}

// Never more certain than the checks, and the words are those the page says anyway.
TEST(SensorPose, NothingLooksMoreCertainThanItsChecks) {
  const auto pose = [](const std::string& kind, const model::Validation& v, bool candidate = false) { return *sensor_pose(pose_run(kind), &v, candidate); };
  const auto good = pose("camera_imu", pose_validation(Outcome::Passed));
  EXPECT_EQ(good.standing, PoseStanding::Passed);
  EXPECT_TRUE(good.position_supported && good.turning_supported);
  EXPECT_EQ(good.note, "");
  for (const auto& [kind, k] : {std::pair<std::string, CollectKind>{"camera_imu", CollectKind::CameraImu}, {"lidar_imu", CollectKind::LidarImu}}) {
    const auto v = pose_validation(Outcome::Passed, CheckStatus::Failed);
    const auto weak = pose(kind, v);
    EXPECT_FALSE(weak.position_supported);
    EXPECT_TRUE(weak.turning_supported);
    EXPECT_NE(weak.note.find("4 of 10"), std::string::npos) << weak.note;
    EXPECT_NE(weak.sentence.find("sits about 10.0 cm"), std::string::npos) << weak.sentence;
    const auto notes = collect_result_notes(k, pose_run(kind), v);
    ASSERT_EQ(notes.size(), 1u);
    EXPECT_EQ(notes[0], weak.note);
  }
  auto old = pose_validation(Outcome::Passed);
  old.checks.clear();  // validated before that check existed
  for (const auto& v : {old, pose_validation(Outcome::Passed, CheckStatus::Skipped)}) {
    EXPECT_FALSE(pose("camera_imu", v).position_supported);
    EXPECT_NE(pose("camera_imu", v).note.find("not recorded"), std::string::npos);
  }
  EXPECT_EQ(pose("lidar_imu", kPassed, true).standing, PoseStanding::Candidate);
  const auto unchecked = *sensor_pose(pose_run("camera_imu"), nullptr, false);
  EXPECT_EQ(unchecked.standing, PoseStanding::NotChecked);
  EXPECT_FALSE(unchecked.position_supported || unchecked.turning_supported);
  EXPECT_EQ(unchecked.sentence.rfind("Not checked yet: ", 0), 0u);
  for (const auto o : {Outcome::Failed, Outcome::Inconclusive, Outcome::NotEvaluated}) {
    const auto bad = pose("camera_imu", pose_validation(o));
    EXPECT_EQ(bad.standing, PoseStanding::NotPassed);
    EXPECT_FALSE(bad.position_supported || bad.turning_supported);
    EXPECT_EQ(bad.sentence.rfind("By this result, which did not pass, ", 0), 0u) << bad.sentence;
  }
}

TEST(SensorPose, WhatIsNotThereIsNotMadeUp) {
  const auto v = pose_validation(Outcome::Passed);
  auto r = pose_run("camera_imu");
  r.result["T_cam_imu"]["translation"] = nullptr;
  const auto p = sensor_pose(r, &v, false);
  ASSERT_TRUE(p.has_value());
  EXPECT_FALSE(p->has_position || p->position_supported);
  EXPECT_NE(p->sentence.find("not known"), std::string::npos) << p->sentence;
  r = pose_run("camera_imu");
  r.result["T_cam_imu"]["rotation"][0] = {0, -1, 0};  // mirrored
  EXPECT_FALSE(sensor_pose(r, &v, false).has_value());
  r = pose_run("camera_imu"), r.result = model::Json::object();
  EXPECT_FALSE(sensor_pose(r, &v, false).has_value());
  r = pose_run("camera_imu"), r.status = model::RunStatus::Failed;
  EXPECT_FALSE(sensor_pose(r, &v, false).has_value());
  r = pose_run("camera_imu"), r.kind = "camera_intrinsics";
  EXPECT_FALSE(sensor_pose(r, &v, false).has_value());
}

// No view is mirrored: right x up points at the viewer, who is on the side the view is named after.
TEST(SensorPose, TheViewsAreNotMirrored) {
  for (const auto& s : kPoseSides) {
    const int right_up = (s.right + 1) % 3 == s.up ? +1 : -1;  // the sign of right x up along the third axis
    EXPECT_EQ(s.toward, 3 - s.right - s.up);
    EXPECT_EQ(s.sign, right_up);
    EXPECT_EQ(std::string(s.seen_from), std::string(s.sign > 0 ? "+" : "−") + "xyz"[s.toward]);
  }
}

}  // namespace
}  // namespace mscal::engine

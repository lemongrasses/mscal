// AprilGrid corners against known ones (KI-18: up to 1.2 of camera_intrinsics they were half a pixel off), and what is said about
// results calculated with the old corners.

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <functional>
#include <map>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "aprilgrid_scene.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/targets/target.hpp"
#include "synthetic.hpp"

namespace mscal {
namespace {

using Scene = testing::AprilGridScene;

struct Mean {
  double x = 0, y = 0;
  int n = 0;
};

targets::AprilGrid grid(int separate, int upsample) {
  targets::AprilGrid g;
  g.tag_rows = g.tag_cols = Scene::kTags, g.tag_size_m = 1, g.tag_spacing = Scene::kSpacing;
  g.tag_border_bits = 2, g.separate_corners = separate, g.upsample = upsample;
  return g;
}

// The mean error in x and in y is under 0.1 px (benchmark_plan.md, addendum 9), however the corners are searched. The checkerboard
// in the same pictures shows that the pictures themselves are drawn where they say.
TEST(AprilGridCorners, AreWhereTheBoardIsInXAndInY) {
  std::map<std::string, Mean> found;
  const auto add = [&](const std::string& how, const std::array<double, 2>& p, const std::vector<cv::Point2d>& truth) {
    cv::Point2d best(1e9, 1e9);
    for (const auto& t : truth) {
      const cv::Point2d e(p[0] - t.x, p[1] - t.y);
      if (cv::norm(e) < cv::norm(best)) best = e;
    }
    if (cv::norm(best) > 3) return;
    auto& m = found[how];
    m.x += best.x, m.y += best.y, ++m.n;
  };
  std::uint64_t seed = 0;
  for (const double side : {50.0, 100.0}) {
    for (const double blur : {0.7, 1.8}) {
      for (const double gap_px : {1.0, 0.3 * side}) {
        for (const double tilt : {0.05, 0.6}) {
          Scene scene;
          scene.gap = gap_px / side;
          cv::Matx33d R;
          cv::Rodrigues(cv::Vec3d(tilt, -tilt / 2, 0.1), R);
          const double f = 1500;
          const cv::Vec3d t = cv::Vec3d(0, 0, f / side) - R * cv::Vec3d(Scene::kWidth / 2, Scene::kHeight / 2, 0);
          const cv::Size size(static_cast<int>(side * Scene::kWidth * 1.3), static_cast<int>(side * Scene::kHeight * 1.5));
          const cv::Matx33d K(f, 0, size.width / 2.0 + 0.3, 0, f, size.height / 2.0 - 0.2, 0, 0, 1);
          const cv::Matx33d H = K * cv::Matx33d(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1), t[1], R(2, 0), R(2, 1), t[2]);
          const cv::Mat img = scene.render(H, size, blur, 2, ++seed);

          std::vector<cv::Point2d> board;
          for (int r = 1; r <= Scene::kRows; ++r) {
            for (int c = 1; c <= Scene::kCols; ++c) board.push_back(Scene::at(H, Scene::kBoardX + c * Scene::kSquare, Scene::kBoardY + r * Scene::kSquare));
          }
          const auto check = targets::make_detector(targets::TargetConfig{targets::Checkerboard{Scene::kRows, Scene::kCols, 1}}).value()->detect(img);
          for (const auto& p : check.image_points) add("checkerboard", p, board);
          for (const auto& [how, separate, upsample, fast] : std::vector<std::tuple<std::string, int, int, bool>>{
                   {"not separated", 0, 1, false}, {"separated", 1, 1, false}, {"separated, upsample 2", 1, 2, false}, {"separated, half size", 1, 1, true}}) {
            const auto d = targets::make_detector(targets::TargetConfig{grid(separate, upsample)}, fast).value()->detect(img);
            for (std::size_t i = 0; i < d.ids.size(); ++i) {
              const int tag = d.ids[i] / 4, r = tag / Scene::kTags, c = tag % Scene::kTags;
              std::vector<cv::Point2d> corners;
              for (const int a : {0, 1}) {
                for (const int b : {0, 1}) corners.push_back(Scene::at(H, c * Scene::kPitch + a, r * Scene::kPitch + b));
              }
              add(how, d.image_points[i], corners);
            }
          }
        }
      }
    }
  }
  ASSERT_EQ(found.size(), 5u);
  for (const auto& [how, m] : found) {
    ASSERT_GE(m.n, 200) << how;
    EXPECT_LT(std::abs(m.x / m.n), 0.1) << how << ", " << m.n << " corners";
    EXPECT_LT(std::abs(m.y / m.n), 0.1) << how << ", " << m.n << " corners";
  }
}

// ---- what is said about results with the old corners

class OldCorners : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_old_corners_" + new_id("t"));
    engine_ = engine::Engine::create_workspace(base_ / "ws", "old corners", model::WorkspaceKind::Project).value();
    cam_ = engine_->add_sensor("cam0", model::SensorRole::Camera).value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }

  std::string import(const std::string& name, const std::function<cv::Mat(const testing::Pose&)>& draw, unsigned seed) {
    fs::create_directories(base_ / name);
    int i = 0;
    for (const auto& p : testing::random_poses(16, 0.24, 0.24, seed)) {
      char f[32];
      std::snprintf(f, sizeof(f), "%04d.png", i++);
      cv::imwrite((base_ / name / f).string(), draw(p));
    }
    engine::DatasetImport imp;
    imp.path = base_ / name, imp.reader = "image_folder", imp.bindings["images"] = cam_;
    return engine_->import_dataset(imp).value().id;
  }

  // Calibrates, checks with a recording of its own and puts the result in use. `version`: rewritten as if that one had made it, and
  // sealed so (test workspace only). Returns what the validation says and what a run that uses the result says.
  std::pair<std::vector<std::string>, std::vector<std::string>> notes(const model::Json& target, const std::function<cv::Mat(const testing::Pose&)>& draw,
                                                                      const std::string& version) {
    engine::TaskSpec spec;
    spec.kind = "camera_intrinsics", spec.sensors = {cam_}, spec.dataset_ids = {import("a", draw, 3)};
    spec.settings["target"] = target;
    spec.validation_data.mode = "dataset", spec.validation_data.dataset_id = import("b", draw, 5);
    const auto run = engine_->start_run(engine_->create_task(spec).value().id).value()->wait().value();
    EXPECT_EQ(run.status, model::RunStatus::Succeeded) << run.message;
    if (!version.empty()) {
      const fs::path file = engine_->store().run_dir(run.id) / "run.json";
      model::Json j = model::Json::parse(std::ifstream(file));
      j["algorithm_version"] = version;
      j["content_sha256"] = store::WorkspaceStore::content_hash(j);
      std::ofstream(file) << j.dump(2);
    }
    const auto v = engine_->validate(run.id, model::ValidationMode::Acceptance);
    EXPECT_TRUE(v.ok()) << v.error().to_string();
    model::AdoptionEvent ev;  // in use whatever the checks say: they are not what is tested
    ev.type = "adopt", ev.slot_key = model::slot_key("camera_intrinsics", {cam_}), ev.run_id = run.id, ev.validation_id = v.value().id;
    EXPECT_TRUE(engine_->store().append_event(ev).ok());

    const auto imu = engine_->add_sensor("imu0", model::SensorRole::Imu).value().id;
    engine::TaskSpec down;  // fails, as there is no IMU data: it says what it was given all the same
    down.kind = "camera_imu_rotation", down.sensors = {cam_, imu}, down.dataset_ids = spec.dataset_ids;
    down.settings["target"] = target;
    const auto task = engine_->create_task(down);
    EXPECT_TRUE(task.ok()) << task.error().to_string();
    const auto started = engine_->start_run(task.value().id);
    EXPECT_TRUE(started.ok()) << started.error().to_string();
    const auto used = started.value()->wait().value();
    return {engine::corner_notes(engine_->store(), engine_->store().run(run.id).value(), &v.value()), engine::corner_notes(engine_->store(), used, nullptr)};
  }

  std::pair<std::vector<std::string>, std::vector<std::string>> aprilgrid(const std::string& version) {
    scene_.checkerboard = false, scene_.gap = Scene::kSpacing;
    auto t = targets::to_json(targets::TargetConfig{grid(0, 1)});
    t["tag_size_m"] = 0.06;
    return notes(t, [&](const testing::Pose& p) {
      cv::Matx33d R;
      cv::Rodrigues(p.rvec, R);
      const double s = 0.06;
      const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
      const cv::Matx33d H = K * cv::Matx33d(s * R(0, 0), s * R(0, 1), p.tvec[0], s * R(1, 0), s * R(1, 1), p.tvec[1], s * R(2, 0), s * R(2, 1), p.tvec[2]);
      return scene_.render(H, {640, 480}, 0.6, 1, 1);
    }, version);
  }

  fs::path base_;
  std::unique_ptr<engine::Engine> engine_;
  std::string cam_;
  Scene scene_;
};

TEST_F(OldCorners, AnAprilGridResultOfAnEarlierVersionSaysSo) {
  const auto [checked, used] = aprilgrid("1.2.0");
  ASSERT_EQ(checked.size(), 1u);
  EXPECT_NE(checked[0].find("half a pixel off (KI-18)"), std::string::npos) << checked[0];
  ASSERT_EQ(used.size(), 1u);
  EXPECT_NE(used[0].find("camera calibration used"), std::string::npos) << used[0];
}

// A workspace from before: old corners throughout, nothing mixed. It opens and says nothing.
TEST_F(OldCorners, AWorkspaceFromBeforeSaysNothing) {
  model::Run up;
  up.id = new_id("run"), up.kind = "camera_intrinsics", up.algorithm_id = "camera_intrinsics.opencv", up.algorithm_version = "1.2.0";
  up.sensors = {cam_}, up.status = model::RunStatus::Succeeded;
  up.selection["resolved_target"] = targets::to_json(targets::TargetConfig{grid(1, 1)});
  ASSERT_TRUE(engine_->store().begin_run(up).ok());
  up = engine_->store().seal_run(up).value();
  model::Validation v;
  v.run_id = up.id, v.validator_id = "camera_intrinsics.reprojection", v.validator_version = "1.3.0";
  v.data["validation_data"] = {{"mode", "dataset"}, {"dataset_id", "gone"}};
  model::Run run;
  run.id = new_id("run"), run.kind = "camera_imu", run.algorithm_id = "camera_imu.accel_lever_arm", run.algorithm_version = "1.5.0";
  model::InputBinding in;
  in.name = "intrinsics", in.source = "active", in.run_id = up.id;
  run.inputs = {in};
  engine_.reset();
  auto again = engine::Engine::open_workspace(base_ / "ws");
  ASSERT_TRUE(again.ok()) << again.error().to_string();
  engine_ = std::move(again).value();
  EXPECT_TRUE(engine::corner_notes(engine_->store(), engine_->store().run(up.id).value(), &v).empty());
  EXPECT_TRUE(engine::corner_notes(engine_->store(), run, nullptr).empty());
  run.algorithm_version = "1.6.0";  // the same, calculated by this version
  EXPECT_EQ(engine::corner_notes(engine_->store(), run, nullptr).size(), 1u);
  EXPECT_EQ(engine::result_notes(engine_->store(), run, nullptr).at(0).brief,
            "The camera calibration used has AprilGrid corners up to half a pixel off. Calibrate the camera again, then this.");
  model::Run gyro = run;  // the second method has had the right corners from its first version on
  gyro.algorithm_id = "camera_imu.gyro_attitude", gyro.algorithm_version = algorithms::Registry::builtin().algorithm(gyro.algorithm_id)->info().version;
  EXPECT_EQ(engine::corner_notes(engine_->store(), gyro, nullptr).size(), 1u);
  v.validator_version = "1.4.0";
  EXPECT_EQ(engine::result_notes(engine_->store(), engine_->store().run(up.id).value(), &v).at(0).brief,
            "Calculated with AprilGrid corners up to half a pixel off. Calibrate the camera again.");
  v.data["validation_data"]["mode"] = "split";
  EXPECT_TRUE(engine::corner_notes(engine_->store(), engine_->store().run(up.id).value(), &v).empty());
}

TEST_F(OldCorners, AnAprilGridResultOfThisVersionSaysNothing) {
  const auto [checked, used] = aprilgrid("");
  EXPECT_TRUE(checked.empty());
  EXPECT_TRUE(used.empty());
}

TEST_F(OldCorners, ACheckerboardResultOfAnEarlierVersionSaysNothing) {
  const auto [checked, used] = notes({{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}}, [](const testing::Pose& p) {
    return testing::render_checkerboard(cv::Matx33d(500, 0, 320, 0, 500, 240, 0, 0, 1), p, 6, 9, 0.03, {640, 480});
  }, "1.2.0");
  EXPECT_TRUE(checked.empty());
  EXPECT_TRUE(used.empty());
}

}  // namespace
}  // namespace mscal

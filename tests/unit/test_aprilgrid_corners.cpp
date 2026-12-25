// AprilGrid corners against known ones (KI-18: up to 1.2 of camera_intrinsics they were half a pixel off), and what is said about
// results calculated with the old corners; also what is said about results refined with an error (KI-57).

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <set>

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

// ---- tags at the edge of the picture (KI-35): what the setting does when it is set, and that nothing is left out when it is not

// Nine tags of 60 px, 18 px apart, straight in front of the camera; the first tag's corner at (x, y).
cv::Mat tags_at(double x, double y, cv::Size size) {
  Scene scene;
  scene.checkerboard = false;
  return scene.render(cv::Matx33d(60, 0, x, 0, 60, y, 0, 0, 1), size, 0.8, 2, 7);
}

targets::Detection search(const cv::Mat& img, int separate, std::optional<double> margin, bool fast) {
  auto g = grid(separate, 1);
  if (margin) g.edge_margin_px = *margin;
  return targets::make_detector(targets::TargetConfig{g}, fast).value()->detect(img);
}

std::set<int> tags_of(const targets::Detection& d) {
  std::set<int> out;
  for (const int id : d.ids) out.insert(id / 4);
  return out;
}

// The board turned by 20 degrees and moved over the left edge step by step. Straight, a cut tag of this size is hardly ever read.
TEST(AprilGridEdge, ATagPartlyOutsideIsLeftOutAndTheOthersDoNotChange) {
  Scene scene;
  scene.checkerboard = false;
  const double c = 60 * std::cos(20 * CV_PI / 180), s = 60 * std::sin(20 * CV_PI / 180);
  std::map<std::string, int> outside_read;
  for (int x = -20; x <= 0; x += 2) {
    const cv::Matx33d H(c, -s, x + 3.6 * s, s, c, 30, 0, 0, 1);
    const cv::Mat img = scene.render(H, {420, 480}, 0.8, 2, 7);
    std::set<int> outside;  // tags with a true corner more than 1 px outside the picture
    for (int id = 0; id < 9 * 4; ++id) {
      const double u = id / 4 % 3 * Scene::kPitch + (id % 2), v = id / 4 / 3 * Scene::kPitch + (id % 4 / 2);
      if (Scene::at(H, u, v).x < -1.5) outside.insert(id / 4);
    }
    for (const int separate : {0, 1}) {
      for (const bool fast : {false, true}) {
        const std::string how = std::to_string(separate) + (fast ? " half size" : "");
        SCOPED_TRACE(how + ", " + std::to_string(x));
        const auto all = search(img, separate, 0, fast), kept = search(img, separate, 4, fast), unsaid = search(img, separate, {}, fast);
        const auto left = tags_of(kept);
        for (const int tag : tags_of(all)) outside_read[how] += static_cast<int>(outside.count(tag));
        for (const int tag : outside) EXPECT_EQ(left.count(tag), 0u) << tag;
        EXPECT_GE(left.size(), 4u);
        EXPECT_EQ(unsaid.ids, all.ids);
        EXPECT_EQ(unsaid.image_points, all.image_points);
        std::map<int, std::array<double, 2>> before;
        for (std::size_t i = 0; i < all.ids.size(); ++i) before[all.ids[i]] = all.image_points[i];
        for (std::size_t i = 0; i < kept.ids.size(); ++i) EXPECT_EQ(kept.image_points[i], before.at(kept.ids[i])) << kept.ids[i];
      }
    }
  }
  ASSERT_EQ(outside_read.size(), 4u);
  for (const auto& [how, n] : outside_read) EXPECT_GE(n, 1) << how << ": none was read without the margin, so the test shows nothing";
}

TEST(AprilGridEdge, ATagInsideStaysUnlessItIsNearerThanTheMargin) {
  const std::set<int> nine = {0, 1, 2, 3, 4, 5, 6, 7, 8}, without_left = {1, 2, 4, 5, 7, 8};
  const double extent = 3 * 60 + 2 * 18;
  for (const int separate : {0, 1}) {
    SCOPED_TRACE(separate);
    EXPECT_EQ(tags_of(search(tags_at(5, 30, {400, 300}), separate, 4, false)), nine);
    EXPECT_EQ(tags_of(search(tags_at(3, 30, {400, 300}), separate, 4, false)), without_left);
    EXPECT_EQ(tags_of(search(tags_at(3, 30, {400, 300}), separate, 2, false)), nine);
    EXPECT_EQ(tags_of(search(tags_at(3, 30, {400, 300}), separate, {}, false)), nine);  // not set: off
    // The other three edges: 5 px and 3 px from the last pixel's centre.
    EXPECT_EQ(tags_of(search(tags_at(399 - 5 - extent, 30, {400, 300}), separate, 4, false)), nine);
    EXPECT_EQ(tags_of(search(tags_at(399 - 3 - extent, 30, {400, 300}), separate, 4, false)), (std::set<int>{0, 1, 3, 4, 6, 7}));
    EXPECT_EQ(tags_of(search(tags_at(60, 3, {400, 300}), separate, 4, false)), (std::set<int>{3, 4, 5, 6, 7, 8}));
    EXPECT_EQ(tags_of(search(tags_at(60, 299 - 3 - extent, {400, 300}), separate, 4, false)), (std::set<int>{0, 1, 2, 3, 4, 5}));
  }
}

TEST(AprilGridEdge, WithFewerThanFourTagsLeftThereIsNoBoard) {
  const cv::Mat img = tags_at(3, 3, {223, 300});  // both outer columns and the first row are too near: two tags are left
  EXPECT_EQ(tags_of(search(img, 1, 0, false)).size(), 9u);
  const auto none = search(img, 1, 4, false);
  EXPECT_FALSE(none.found());
  EXPECT_TRUE(none.ids.empty());
}

// ---- the drawing itself

// The scene as it was on 2026-12-23, before the number of tags, their spacing and the camera could be chosen. Kept only as the
// reference of the next test (and not as numbers, which differ from one processor to another).
struct SceneOf20261223 {
  static constexpr int kTags = 3, kRows = 5, kCols = 6;  // tags each way; inner corners of the checkerboard
  static constexpr double kSpacing = 0.3, kPitch = 1 + kSpacing, kSquare = 0.5;  // in tag sides
  static constexpr double kBoardX = kTags * kPitch + 0.8, kBoardY = 0.3;         // the checkerboard's outer corner
  static constexpr double kWidth = kBoardX + (kCols + 1) * kSquare, kHeight = kTags * kPitch;

  double gap = kSpacing;     // from a tag's corner to the small black square beside it, in tag sides; kSpacing: no squares
  bool checkerboard = true;

  SceneOf20261223() {
    apriltag_family_t* f = tag36h11_create();
    for (int id = 0; id < kTags * kTags; ++id) {
      for (std::uint32_t i = 0; i < f->nbits; ++i) {  // data one cell further in than with one border bit
        white_[id][f->bit_y[i] + 1][f->bit_x[i] + 1] = ((f->codes[id] >> (f->nbits - 1 - i)) & 1) != 0;
      }
    }
    tag36h11_destroy(f);
  }

  // (u, v) in tag sides: right and down from the first tag's corner.
  bool black(double u, double v) const {
    const double half = kSpacing / 2 - gap;
    if (half > 1e-9) {
      const auto nearest = [](double x) { return std::round((x + kSpacing / 2) / kPitch) * kPitch - kSpacing / 2; };
      const double a = nearest(u), b = nearest(v), end = kTags * kPitch;
      if (a > -kPitch / 2 && b > -kPitch / 2 && a < end && b < end && std::abs(u - a) < half && std::abs(v - b) < half) return true;
    }
    if (u >= 0 && v >= 0) {
      const int c = static_cast<int>(u / kPitch), r = static_cast<int>(v / kPitch);
      const double a = u - c * kPitch, b = v - r * kPitch;
      if (c < kTags && r < kTags && a < 1 && b < 1) return !white_[r * kTags + c][std::min(9, static_cast<int>(b * 10))][std::min(9, static_cast<int>(a * 10))];
    }
    const double x = (u - kBoardX) / kSquare, y = (v - kBoardY) / kSquare;
    return checkerboard && x >= 0 && y >= 0 && x < kCols + 1 && y < kRows + 1 && (static_cast<int>(x) + static_cast<int>(y)) % 2 == 0;
  }

  // H: from (u, v, 1) to pixels.
  cv::Mat render(const cv::Matx33d& H, cv::Size size, double blur, double noise, std::uint64_t seed) const {
    constexpr int S = 5;
    const cv::Matx33d back = H.inv();
    cv::Mat img(size, CV_32F);
    for (int y = 0; y < size.height; ++y) {
      for (int x = 0; x < size.width; ++x) {
        int dark = 0;
        for (int a = 0; a < S; ++a) {
          for (int b = 0; b < S; ++b) {
            const cv::Vec3d p = back * cv::Vec3d(x + (b + 0.5) / S - 0.5, y + (a + 0.5) / S - 0.5, 1);
            dark += black(p[0] / p[2], p[1] / p[2]) ? 1 : 0;
          }
        }
        img.at<float>(y, x) = 210.F - 170.F * static_cast<float>(dark) / (S * S);
      }
    }
    if (blur > 0) cv::GaussianBlur(img, img, {}, blur);
    cv::Mat n(size, CV_32F), out;
    cv::RNG rng(seed);
    rng.fill(n, cv::RNG::NORMAL, 0, noise);
    img += n;
    img.convertTo(out, CV_8U);
    return out;
  }

  static cv::Point2d at(const cv::Matx33d& H, double u, double v) {
    const cv::Vec3d p = H * cv::Vec3d(u, v, 1);
    return {p[0] / p[2], p[1] / p[2]};
  }

 private:
  bool white_[kTags * kTags][10][10] = {};
};

bool same_picture(const cv::Mat& a, const cv::Mat& b) { return a.size() == b.size() && a.type() == b.type() && cv::norm(a, b, cv::NORM_INF) == 0; }

TEST(AprilGridScene, StillDrawsTheSamePicturesBitForBit) {
  int n = 0;
  for (const double gap : {0.02, 0.1, 0.3}) {
    for (const bool checkerboard : {true, false}) {
      for (const double blur : {0.0, 0.7}) {
        SceneOf20261223 was;
        Scene is;
        was.gap = is.gap = gap, was.checkerboard = is.checkerboard = checkerboard;
        const cv::Matx33d H(41.3, 3.1, 60.2, -2.7, 42.9, 40.4, 0.004, -0.006, 1);
        const cv::Mat a = was.render(H, {420, 260}, blur, 2, ++n), b = is.render(H, {420, 260}, blur, 2, n);
        EXPECT_TRUE(same_picture(a, b)) << "gap " << gap << ", checkerboard " << checkerboard << ", blur " << blur;
        EXPECT_FALSE(same_picture(a, is.render(H, {420, 260}, blur, 2, n + 1000)));  // the comparison sees a difference
      }
    }
  }
}

TEST(AprilGridScene, SixTagsWithAnotherSpacingAreWhereItSays) {
  testing::AprilGridSceneOf<6> scene;
  scene.checkerboard = false, scene.spacing = scene.gap = 0.36;
  const cv::Matx33d H(60, 2, 50, -3, 61, 60, 0, 0, 1);
  auto g = grid(1, 1);
  g.tag_rows = g.tag_cols = 6, g.tag_spacing = 0.36;
  const auto d = targets::make_detector(targets::TargetConfig{g}).value()->detect(scene.render(H, {620, 620}, 0.7, 2, 1));
  ASSERT_EQ(d.ids.size(), 4u * 36u);
  for (std::size_t i = 0; i < d.ids.size(); ++i) {
    const int tag = d.ids[i] / 4, r = tag / 6, c = tag % 6;
    double nearest = 1e9;
    for (const int a : {0, 1}) {
      for (const int b : {0, 1}) {
        const auto p = scene.at(H, c * 1.36 + a, r * 1.36 + b);
        nearest = std::min(nearest, std::hypot(d.image_points[i][0] - p.x, d.image_points[i][1] - p.y));
      }
    }
    EXPECT_LT(nearest, 0.5) << "corner " << d.ids[i];
  }
}

// The board as the program takes it to be: only then does a pose fit. With the first row at the top each tag is right and the board is not.
TEST(AprilGridScene, WithTheFirstRowBelowItIsTheBoardOfTheProgram) {
  testing::AprilGridSceneOf<6> scene;
  scene.checkerboard = false;
  const cv::Matx33d H(60, 2, 50, -3, 61, 60, 0.0002, -0.0003, 1);
  auto g = grid(1, 1);
  g.tag_rows = g.tag_cols = 6;
  const auto largest_misfit = [&] {
    const auto d = targets::make_detector(targets::TargetConfig{g}).value()->detect(scene.render(H, {620, 620}, 0.7, 2, 1));
    std::vector<cv::Point2d> board, seen, back;
    for (std::size_t i = 0; i < d.ids.size(); ++i) {
      const auto p = targets::object_point(targets::TargetConfig{g}, d.ids[i]);
      board.emplace_back(p[0], p[1]);
      seen.emplace_back(d.image_points[i][0], d.image_points[i][1]);
    }
    EXPECT_EQ(board.size(), 4u * 36u);
    if (board.size() < 4) return 1e9;
    cv::perspectiveTransform(board, back, cv::findHomography(board, seen));
    double most = 0;
    for (std::size_t i = 0; i < back.size(); ++i) most = std::max(most, cv::norm(back[i] - seen[i]));
    return most;
  };
  EXPECT_GT(largest_misfit(), 10);
  scene.first_row_below = true;
  EXPECT_LT(largest_misfit(), 0.5);
}

// A cover whose edge runs inside the black border of a row of tags: each tag is whole or not there. Drawn to the edge, a cut tag is read all the
// same, with false corners.
TEST(AprilGridScene, ACoverLeavesWholeTagsOnly) {
  testing::AprilGridSceneOf<6> scene;
  scene.checkerboard = false;
  const cv::Matx33d H(60, 2, 50, -3, 61, 60, 0, 0, 1);
  auto g = grid(1, 1);
  g.tag_rows = g.tag_cols = 6;
  const double extent = 6 * 1.3 - 0.3;
  for (const int axis : {0, 1}) {
    for (const auto& [from, to] : std::vector<std::pair<double, double>>{{0, (1.3 * 2 + 0.96) / extent}, {(1.3 * 3 + 0.04) / extent, 1}}) {
      scene.cover_axis = axis, scene.free_from = from, scene.free_to = to;
      const auto d = targets::make_detector(targets::TargetConfig{g}).value()->detect(scene.render(H, {620, 620}, 0.7, 2, 1));
      EXPECT_EQ(d.ids.size(), 4u * 12u);  // two of the six rows are whole
      for (std::size_t i = 0; i < d.ids.size(); ++i) {
        const int tag = d.ids[i] / 4, r = tag / 6, c = tag % 6;
        double nearest = 1e9;
        for (const int a : {0, 1}) {
          for (const int b : {0, 1}) {
            const auto p = scene.at(H, c * 1.3 + a, r * 1.3 + b);
            nearest = std::min(nearest, std::hypot(d.image_points[i][0] - p.x, d.image_points[i][1] - p.y));
          }
        }
        EXPECT_LT(nearest, 0.5) << "corner " << d.ids[i];
      }
    }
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

// KI-57: results refined before 1.7.2 say so where they are shown, and nothing else does.
class RefinedNote : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_refined_note_" + new_id("t"));
    engine_ = engine::Engine::create_workspace(base_ / "ws", "t", model::WorkspaceKind::Project).value();
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }
  std::vector<engine::ResultNote> notes(const char* algorithm, const std::string& version, const char* refinement) {
    model::Run run;
    run.id = new_id("run"), run.kind = "camera_imu", run.algorithm_id = algorithm, run.algorithm_version = version, run.status = model::RunStatus::Succeeded;
    if (*refinement) run.result["refinement"] = refinement;
    return engine::result_notes(engine_->store(), run, nullptr);
  }
  fs::path base_;
  std::unique_ptr<engine::Engine> engine_;
};

TEST_F(RefinedNote, OnlyResultsRefinedBeforeTheFixSaySo) {
  const char* today = "camera_imu.accel_lever_arm";
  for (const char* old : {"1.1.0", "1.6.0", "1.7.0", "1.7.1"}) {
    const auto n = notes(today, old, "ceres");
    ASSERT_EQ(n.size(), 1u) << old;
    EXPECT_NE(n[0].full.find("(KI-57)"), std::string::npos) << n[0].full;
    EXPECT_NE(n[0].full.find("Calculate it again"), std::string::npos) << n[0].full;
    EXPECT_NE(n[0].brief.find("Calculate it again"), std::string::npos) << n[0].brief;
    EXPECT_TRUE(notes(today, old, "none").empty()) << old;
    EXPECT_TRUE(notes(today, old, "").empty()) << old;  // a failed run has no result
  }
  for (const char* fixed : {"1.7.2", "1.7.10", "1.8.0", "2.0.0"}) EXPECT_TRUE(notes(today, fixed, "ceres").empty()) << fixed;
  EXPECT_TRUE(notes(today, algorithms::Registry::builtin().algorithm(today)->info().version, "ceres").empty());
  EXPECT_TRUE(notes("camera_imu.gyro_attitude", "1.2.0", "none").empty());
}

}  // namespace
}  // namespace mscal

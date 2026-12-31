// Whether the board is bent (KI-23): boards of known shape on calculated corners, and what the validator, the record, the notes and
// the details say. Synthetic. The numbers on real recordings: docs/evidence/bent_board_runs.md.

#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <limits>
#include <random>

#include <opencv2/calib3d.hpp>

#include "camera_intrinsics/board_shape.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "synthetic.hpp"

namespace mscal::algorithms::camera_intrinsics {
namespace {

using State = BoardShape::State;

const targets::TargetConfig kChecker{targets::Checkerboard{7, 10, 0.06}};
targets::TargetConfig april() {
  targets::AprilGrid g;
  g.tag_rows = 6, g.tag_cols = 6, g.tag_size_m = 0.066, g.tag_spacing = 0.3;
  return targets::TargetConfig{g};
}

struct Made {
  double rows = 0, columns = 0, twist = 0;  // mm behind the middle, as the check gives them
  double k3 = 0, noise_px = 0.15, outwards_px = 0, tilt = 1;
  int pictures = 40;
  bool fisheye = false;
};

CameraModel camera(const Made& m) {
  CameraModel c;
  c.width = 1200, c.height = 900, c.fx = 800, c.fy = 802, c.cx = 605, c.cy = 441;
  c.model = m.fisheye ? "pinhole-equi" : "pinhole-radtan";
  c.dist = m.fisheye ? std::vector<double>{0.01, -0.004, 0.001, 0} : std::vector<double>{-0.28, 0.08, 2e-4, -1e-4};
  return c;
}

// OpenCV's own projection, not the one the check uses. The camera the views come with is the run's: it may lack the true one's k3.
std::vector<View> views(const targets::TargetConfig& board, const Made& m) {
  const CameraModel cam = camera(m);
  const auto* grid = std::get_if<targets::AprilGrid>(&board);
  const int n = targets::point_count(board);
  const auto last = targets::object_point(board, grid ? n - 2 : n - 1);
  double w = 0, h = 0;
  for (int i = 0; i < n; ++i) w = std::max(w, targets::object_point(board, i)[0]), h = std::max(h, targets::object_point(board, i)[1]);
  EXPECT_GT(last[0] + last[1], 0);
  std::mt19937 rng(5);
  std::normal_distribution<double> noise(0, m.noise_px);
  std::vector<View> out;
  auto poses = testing::random_poses(m.pictures, w, h, 3);
  for (std::size_t k = 0; k < poses.size(); ++k) {
    cv::Vec3d r = poses[k].rvec * m.tilt;
    cv::Matx33d R0, R;
    cv::Rodrigues(poses[k].rvec, R0), cv::Rodrigues(r, R);
    const cv::Vec3d middle(w / 2, h / 2, 0), t = R0 * middle + poses[k].tvec - R * middle;
    View v;
    v.frame_index = static_cast<int>(k), v.timestamp_ns = static_cast<std::int64_t>(k) * 500'000'000;
    v.rvec = r, v.tvec = t, v.has_pose = true;
    std::vector<cv::Point3d> bent;
    for (int i = 0; i < n; ++i) {
      const auto o = targets::object_point(board, i);
      const double X = 2 * o[0] / w - 1, Y = 2 * o[1] / h - 1;
      v.ids.push_back(i);
      v.object_points.emplace_back(static_cast<float>(o[0]), static_cast<float>(o[1]), 0.f);
      bent.emplace_back(o[0], o[1], 1e-3 * (m.rows * X * X + m.columns * Y * Y + m.twist * X * Y));  // z points away from the camera
    }
    std::vector<cv::Point2d> q;
    if (m.fisheye) cv::fisheye::projectPoints(bent, q, cv::Affine3d(r, t), cam.K(), cam.dist);
    else cv::projectPoints(bent, r, t, cam.K(), std::vector<double>{cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3], m.k3}, q);
    for (std::size_t i = 0; i < q.size(); ++i) {
      cv::Point2d out_of_tag(0, 0);
      if (grid) {
        const std::size_t tag = i / 4 * 4;
        out_of_tag = q[i] - (q[tag] + q[tag + 1] + q[tag + 2] + q[tag + 3]) * 0.25;
        out_of_tag *= m.outwards_px / cv::norm(out_of_tag);
      }
      const double dy = noise(rng);  // y first: draws.hpp
      const double dx = noise(rng);
      v.image_points.emplace_back(cv::Point2d(q[i].x + dx, q[i].y + dy) + out_of_tag);
    }
    out.push_back(std::move(v));
  }
  return out;
}

BoardShape found(const targets::TargetConfig& board, const Made& m) { return board_shape(camera(m), views(board, m), board); }

void expect_as_made(const BoardShape& s, const Made& m) {
  ASSERT_TRUE(s.has_values()) << s.sentence;
  EXPECT_NEAR(s.rows_mm, m.rows, 0.3);
  EXPECT_NEAR(s.columns_mm, m.columns, 0.3);
  EXPECT_NEAR(s.twist_mm, m.twist, 0.3);
  EXPECT_GE(s.rows_u_mm, 0.5);
  EXPECT_LT(s.rows_u_mm, 0.7);
}

TEST(BoardShape, AFlatBoardIsQuiet) {
  for (const auto& board : {kChecker, april()}) {
    const Made m;
    const auto s = found(board, m);
    expect_as_made(s, m);
    EXPECT_EQ(s.state, State::Quiet);
    EXPECT_EQ(s.sentence, "No bend above 3 mm found. A smaller one can still change the focal length.");
  }
}

TEST(BoardShape, ABentBoardIsFoundInItsDirectionAndSense) {
  struct Case {
    double rows, columns;
    std::string says;
  };
  for (const auto& c : {Case{6.5, 2, "along its rows the two ends lie 6."}, Case{-5, 0, "along its rows the middle lies "}, Case{1, 5, "along its columns the two ends lie "}}) {
    for (const auto& board : {kChecker, april()}) {
      Made m;
      m.rows = c.rows, m.columns = c.columns, m.twist = -0.5;
      const auto s = found(board, m);
      expect_as_made(s, m);
      EXPECT_EQ(s.state, State::Bent);
      EXPECT_NE(s.sentence.find("The board seems bent: " + c.says), std::string::npos) << s.sentence;
      EXPECT_NE(s.sentence.find("more than 3 mm. A bent board gives a wrong focal length. Check it with a ruler along the middle "), std::string::npos) << s.sentence;
    }
  }
}

// The bend is said for the board's own two sides, also when its squares are not square (ADR-0013).
TEST(BoardShape, ABoardWithTwoSquareSizes) {
  targets::Checkerboard c;
  c.rows = 7, c.cols = 10, c.col_spacing_m = 0.05, c.row_spacing_m = 0.06;
  Made m;
  m.rows = 6.5, m.columns = -2;
  expect_as_made(found(targets::TargetConfig{c}, m), m);
}

// The false alarm on the owner's checkerboard: a lens term the run leaves out looked like a bend. And it must not hide a real one.
TEST(BoardShape, ALensTermTheRunLeavesOutIsNoBendAndHidesNone) {
  for (const double rows : {0.0, 4.0}) {
    Made m;
    m.k3 = -0.03, m.rows = rows;
    const auto s = found(kChecker, m);
    expect_as_made(s, m);
    EXPECT_TRUE(s.k3_solved);
    EXPECT_EQ(s.state, rows > 0 ? State::Bent : State::Quiet);
  }
}

TEST(BoardShape, TheFisheyeModelAndCornersFoundOutwards) {
  Made m;
  m.fisheye = true, m.rows = 4, m.outwards_px = 0.5;
  const auto s = found(april(), m);
  expect_as_made(s, m);
  EXPECT_FALSE(s.k3_solved);
  EXPECT_EQ(s.state, State::Bent);
}

TEST(BoardShape, ATwistIsShownAndNotJudged) {
  Made m;
  m.twist = 6;
  const auto s = found(kChecker, m);
  expect_as_made(s, m);
  EXPECT_EQ(s.state, State::Quiet);
  EXPECT_NE(s.numbers().find("mm (not judged)"), std::string::npos) << s.numbers();
  EXPECT_FALSE(s.to_json()["twist_judged"].get<bool>());
}

TEST(BoardShape, PicturesThatCannotTellSaySo) {
  Made m;
  m.tilt = 0.2, m.noise_px = 2, m.pictures = 10;
  const auto s = found(kChecker, m);
  EXPECT_EQ(s.state, State::CannotTell) << s.numbers();
  EXPECT_EQ(s.sentence, "The pictures cannot tell whether the board is bent by 3 mm. Tilt the board more, and in more directions.");
  m.tilt = 0.05;  // next to no tilt: there is no value at all
  EXPECT_NE(found(kChecker, m).state, State::Quiet);
  EXPECT_NE(found(kChecker, m).state, State::Bent);
}

TEST(BoardShape, WithoutAValueItSaysWhy) {
  Made m;
  m.pictures = 7;
  EXPECT_EQ(found(kChecker, m).sentence, "Board shape not checked: fewer than 8 pictures.");
  m.pictures = 12;
  EXPECT_EQ(board_shape(camera(m), views(kChecker, m), targets::TargetConfig{targets::CheckerboardSet{0.06}}).sentence, "Board shape not checked: each board is seen in one position only.");
  EXPECT_EQ(board_shape(camera(m), views(kChecker, m), std::nullopt).state, State::NotChecked);
  auto broken = views(kChecker, m);
  broken[3].image_points[0].x = std::numeric_limits<float>::quiet_NaN();
  const auto s = board_shape(camera(m), broken, kChecker);
  EXPECT_EQ(s.sentence, "Board shape not checked: the calculation did not end.");
  EXPECT_FALSE(s.to_json().contains("rows_mm"));
}

TEST(BoardShape, TheRuleAtItsLimit) {
  const auto state = [](double rows, double u, double columns = 0, double cu = 0.5) {
    BoardShape s;
    s.rows_mm = rows, s.rows_u_mm = u, s.columns_mm = columns, s.columns_u_mm = cu;
    judge(s);
    return s.state;
  };
  EXPECT_EQ(state(3.0, 0.5), State::Quiet);
  EXPECT_EQ(state(-3.1, 1.5), State::Bent);
  EXPECT_EQ(state(3.1, 1.6), State::CannotTell);
  EXPECT_EQ(state(6.3, 1.6), State::Bent);           // twice the uncertainty above it
  EXPECT_EQ(state(0.1, 1.6), State::CannotTell);
  EXPECT_EQ(state(0.1, 1.6, 4), State::Bent);        // one that warns is enough
  EXPECT_EQ(state(0.1, 0.5, 0.1, 1.6), State::CannotTell);
}

// The validator, on a run whose stored corners are those of the board made above.
class BoardShapeRecord : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_board_shape_" + new_id("t"));
    fs::create_directories(base_ / "run" / "artifacts");
    engine_ = engine::Engine::create_workspace(base_ / "ws", "t", model::WorkspaceKind::Project).value();
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }
  model::Validation validated(const Made& m) {
    run_ = model::Run();
    run_.id = new_id("run"), run_.kind = "camera_intrinsics", run_.algorithm_id = kAlgorithmId, run_.algorithm_version = kAlgorithmVersion;
    run_.status = model::RunStatus::Succeeded, run_.result = camera(m).to_json();
    run_.selection["resolved_target"] = targets::to_json(kChecker);
    std::ofstream(base_ / "run" / "artifacts" / "calibration_views.json") << views_to_json(views(kChecker, m)).dump();
    model::Task task;
    CancelToken cancel;
    ValidationContext ctx{run_, base_ / "run", task, model::ValidationMode::Acceptance, {}, {}, cancel};
    const auto validator = Registry::builtin().validator(kValidatorId);
    const auto out = validator->validate(ctx);
    model::Validation v;
    v.run_id = run_.id, v.validator_id = validator->id(), v.validator_version = validator->version();
    v.checks = out.checks, v.data = out.data, v.outcome = model::compute_outcome(v.checks);
    return v;
  }
  static const model::CheckResult& check(const model::Validation& v) {
    return *std::find_if(v.checks.begin(), v.checks.end(), [](const auto& c) { return c.id == kBoardShapeCheck; });
  }
  std::vector<std::string> notes(const model::Validation& v) { return engine::corner_notes(engine_->store(), run_, &v); }
  bool in_details(const model::Validation& v, const std::string& words) {
    const auto r = engine::collect_result(engine::CollectKind::CameraIntrinsics, run_, v);
    return std::any_of(r.details.begin(), r.details.end(), [&](const auto& d) { return d.rfind("Board shape: ", 0) == 0 && d.find(words) != std::string::npos; });
  }
  fs::path base_;
  std::unique_ptr<engine::Engine> engine_;
  model::Run run_;
};

TEST_F(BoardShapeRecord, ABentBoardIsANoteAndNeverDecides) {
  Made m;
  const auto flat = validated(m);
  EXPECT_EQ(check(flat).status, model::CheckStatus::Passed);
  EXPECT_TRUE(notes(flat).empty());
  EXPECT_TRUE(in_details(flat, "No bend above 3 mm found."));
  EXPECT_TRUE(in_details(flat, "twist"));
  EXPECT_EQ(flat.data["board_shape"]["state"], "quiet");

  m.rows = 6;
  auto bent = validated(m);
  EXPECT_EQ(check(bent).status, model::CheckStatus::Failed);
  EXPECT_EQ(check(bent).check_class, model::CheckClass::Advisory);
  EXPECT_NEAR(bent.data["board_shape"]["rows_mm"].get<double>(), 6, 0.3);
  auto without = bent.checks;
  without.erase(std::remove_if(without.begin(), without.end(), [](const auto& c) { return c.id == kBoardShapeCheck; }), without.end());
  EXPECT_EQ(bent.outcome, model::compute_outcome(without));
  ASSERT_EQ(notes(bent).size(), 1u);
  EXPECT_EQ(notes(bent)[0], bent.data["board_shape"]["sentence"].get<std::string>());
  EXPECT_TRUE(in_details(bent, "along the rows +"));
  const auto brief = engine::result_notes(engine_->store(), run_, &bent);
  ASSERT_EQ(brief.size(), 1u);
  EXPECT_EQ(brief[0].full, notes(bent)[0]);
  EXPECT_EQ(brief[0].brief.rfind("The board seems bent: ", 0), 0u) << brief[0].brief;
  EXPECT_NE(brief[0].brief.find(" along its rows, more than 3\u00a0mm. The focal length may be wrong."), std::string::npos) << brief[0].brief;
  for (const auto& b : engine::collect_result(engine::CollectKind::CameraIntrinsics, run_, bent).bars) EXPECT_NE(b.id, kBoardShapeCheck);

  bent.validator_version = "1.4.0", bent.checks = without, bent.data.erase("board_shape");  // as validator 1.4 wrote it
  EXPECT_TRUE(notes(bent).empty());
  EXPECT_TRUE(engine::board_shape_text(&bent).empty());
}

// The short sentence: the numbers of the record, for the direction the whole one names, and no line can end inside a number.
TEST_F(BoardShapeRecord, TheShortSentenceSaysWhatTheWholeOneNames) {
  model::Validation v;
  v.validator_id = kValidatorId, v.validator_version = "1.5.0";
  const auto brief = [&](double rows, double rows_u, double columns, double columns_u) {
    BoardShape s;
    s.rows_mm = rows, s.rows_u_mm = rows_u, s.columns_mm = columns, s.columns_u_mm = columns_u;
    judge(s);
    v.data[kBoardShapeCheck] = s.to_json();
    const auto n = engine::result_notes(engine_->store(), run_, &v);
    return n.empty() ? std::string() : n[0].brief;
  };
  EXPECT_EQ(brief(4.5, 0.5, 0.2, 0.5), "The board seems bent: 4.5\u00a0mm (±\u00a00.5) along its rows, more than 3\u00a0mm. The focal length may be wrong.");
  EXPECT_EQ(brief(0.2, 0.5, -4.04, 0.7), "The board seems bent: 4.0\u00a0mm (±\u00a00.7) along its columns, more than 3\u00a0mm. The focal length may be wrong.");
  EXPECT_NE(brief(4, 0.5, -6, 0.6).find("6.0\u00a0mm (±\u00a00.6) along its columns,"), std::string::npos);  // both: the whole sentence names the larger one
  EXPECT_EQ(brief(0.2, 0.5, 0.1, 0.5), "");
  // A record without the numbers: the warning is there all the same, in its own words.
  brief(4.5, 0.5, 0.2, 0.5);
  v.data[kBoardShapeCheck].erase("rows_u_mm");
  const auto n = engine::result_notes(engine_->store(), run_, &v);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_EQ(n[0].brief, n[0].full);
}

TEST_F(BoardShapeRecord, WithoutAValueTheRecordAndTheDetailsSayWhy) {
  Made m;
  m.pictures = 7;
  const auto v = validated(m);
  EXPECT_EQ(check(v).status, model::CheckStatus::Skipped);
  EXPECT_TRUE(check(v).value.is_null());
  EXPECT_EQ(v.data["board_shape"]["state"], "not_checked");
  EXPECT_TRUE(notes(v).empty());
  EXPECT_TRUE(in_details(v, "fewer than 8 pictures."));
}

}  // namespace
}  // namespace mscal::algorithms::camera_intrinsics

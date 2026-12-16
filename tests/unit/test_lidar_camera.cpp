// LiDAR-camera plane geometry: known-answer tests on synthetic points.

#include <gtest/gtest.h>

#include <random>

#include <opencv2/calib3d.hpp>

#include "lidar_camera/lidar_camera.hpp"
#include "lidar_camera/planes.hpp"
#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::lidar_camera {
namespace {

cv::Matx33d rot(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

// Points on a w x h patch of the plane through `centre` with normal `n` (grid spacing `step`).
std::vector<cv::Vec3d> patch(const cv::Vec3d& centre, cv::Vec3d n, double w, double h, double step, double noise,
                             std::mt19937& rng) {
  n /= cv::norm(n);
  cv::Vec3d u = std::abs(n[0]) < 0.9 ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
  u -= u.dot(n) * n;
  u /= cv::norm(u);
  const cv::Vec3d v = n.cross(u);
  std::normal_distribution<double> e(0.0, noise);
  std::vector<cv::Vec3d> out;
  for (double a = -w / 2; a <= w / 2; a += step) {
    for (double b = -h / 2; b <= h / 2; b += step) out.push_back(centre + a * u + b * v + e(rng) * n);
  }
  return out;
}

// Ground truth used by several tests: x_cam = R x_lidar + t.
const Pose kTruth{rot({0.02, -0.03, 0.01}) * cv::Matx33d(0, -1, 0, 0, 0, -1, 1, 0, 0), {0.06, -0.08, -0.27}};

// Board planes in the camera frame (centre, normal pointing back at the camera).
struct CamBoard {
  cv::Vec3d centre, normal;
};
const std::vector<CamBoard> kBoards = {
    {{-1.5, 0.2, 3.0}, {0.5, 0.0, -0.87}}, {{0.0, 0.5, 2.6}, {0.0, -0.45, -0.9}}, {{1.4, 0.3, 3.2}, {-0.45, 0.0, -0.9}},
    {{0.3, -0.8, 6.5}, {0.1, 0.1, -0.99}},  {{-0.6, 1.0, 3.4}, {0.15, -0.6, -0.78}}, {{1.0, -0.2, 4.0}, {-0.2, 0.3, -0.93}},
};

std::vector<PlaneGroup> board_groups(double noise, unsigned seed, double distance_scale = 1.0) {
  std::mt19937 rng(seed);
  std::vector<PlaneGroup> groups;
  for (const auto& b : kBoards) {
    PlaneGroup g;
    const cv::Vec3d n = b.normal / cv::norm(b.normal);
    // The camera's plane, optionally with its distance mis-scaled (e.g. a wrong square size).
    g.cam_plane = oriented(n, -n.dot(b.centre) / distance_scale);
    for (const auto& pc : patch(b.centre, n, 0.6, 0.45, 0.03, noise, rng)) {
      g.lidar_points.push_back(kTruth.R.t() * (pc - kTruth.t));
    }
    groups.push_back(std::move(g));
  }
  return groups;
}

TEST(LidarCameraPlanes, FitAndTransformPlane) {
  std::mt19937 rng(1);
  const auto pts = patch({0.5, -0.2, 4.0}, {0.2, 0.1, -1.0}, 1.0, 1.0, 0.05, 0.0, rng);
  double rms = 1;
  const Plane p = fit_plane(pts, &rms);
  EXPECT_LT(rms, 1e-9);
  EXPECT_GT(p.d, 0);
  for (const auto& q : pts) EXPECT_NEAR(p.n.dot(q) + p.d, 0.0, 1e-9);
  // A camera plane moved into the LiDAR frame contains the transformed points.
  const Plane l = to_lidar(p, kTruth.R, kTruth.t);
  for (const auto& q : pts) EXPECT_NEAR(l.n.dot(kTruth.R.t() * (q - kTruth.t)) + l.d, 0.0, 1e-9);
}

TEST(LidarCameraPlanes, AlignPlanesRecoversPoseExactly) {
  std::vector<std::pair<Plane, Plane>> pairs;
  for (const auto& b : kBoards) {
    const cv::Vec3d n = b.normal / cv::norm(b.normal);
    const Plane cam = oriented(n, -n.dot(b.centre));
    pairs.push_back({cam, to_lidar(cam, kTruth.R, kTruth.t)});
  }
  const Pose p = align_planes(pairs, {0, 0, 0}, 1e-9);
  EXPECT_LT(rotation_angle_deg(p.R, kTruth.R), 1e-6);
  EXPECT_LT(cv::norm(p.t - kTruth.t), 1e-6);
}

TEST(LidarCameraPlanes, PointToPlaneRefinementFromPerturbedStart) {
  const auto groups = board_groups(0.01, 3);
  Pose start = kTruth;
  start.R = rot({0.06, -0.05, 0.04}) * start.R;  // ~5 deg
  start.t += cv::Vec3d(0.15, -0.1, 0.12);
  const auto r = refine_point_to_plane(groups, start);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.pose.R, kTruth.R), 0.15);
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 0.01);
  EXPECT_NEAR(r.rms, 0.01, 0.002);  // ~ the injected noise
  // The reported uncertainty is consistent with the actual error (synthetic, independent noise).
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 5 * std::sqrt(r.covariance(3, 3) + r.covariance(4, 4) + r.covariance(5, 5)));
  EXPECT_NEAR(r.scale, 1.0, 1e-12);  // not estimated
}

TEST(LidarCameraPlanes, DistanceScaleIsRecovered) {
  const auto groups = board_groups(0.005, 4, 0.98);  // camera distances 2% too long
  const auto rigid = refine_point_to_plane(groups, kTruth);
  const auto scaled = refine_point_to_plane(groups, kTruth, 50, true);
  ASSERT_TRUE(scaled.ok);
  EXPECT_NEAR(scaled.scale, 0.98, 0.002);
  EXPECT_LT(scaled.rms, rigid.rms);
  EXPECT_LT(rotation_angle_deg(scaled.pose.R, kTruth.R), 0.2);  // scale, translation and rotation are coupled
}

// rotation_from = board_normals: rotation from the boards' LiDAR normals, then t and s in closed form.
TEST(LidarCameraPlanes, SolveFromNormalsIsExactWithoutNoise) {
  const auto groups = board_groups(0.0, 5, 0.98);
  Pose start = kTruth;
  start.R = rot({0.03, -0.02, 0.02}) * start.R;  // ~2 deg: only orients the LiDAR normals
  start.t += cv::Vec3d(0.1, -0.1, 0.1);           // not used
  const auto r = solve_from_normals(groups, start, 30, true);
  ASSERT_TRUE(r.ok);
  EXPECT_LT(rotation_angle_deg(r.pose.R, kTruth.R), 1e-6);
  EXPECT_LT(cv::norm(r.pose.t - kTruth.t), 1e-9);
  EXPECT_NEAR(r.scale, 0.98, 1e-9);
  EXPECT_LT(r.rms, 1e-9);
  const auto rigid = solve_from_normals(board_groups(0.0, 5), start, 30, false);
  ASSERT_TRUE(rigid.ok);
  EXPECT_LT(cv::norm(rigid.pose.t - kTruth.t), 1e-9);
  EXPECT_NEAR(rigid.scale, 1.0, 1e-12);  // not estimated
}

// Board outline: a 0.7 x 0.5 m board (inner corners 0.5 x 0.3 m, 10 cm border all round) tilted
// 4 m in front of the camera, a wall 1 m behind it; LiDAR points on a 1 cm grid.
TEST(LidarCameraPlanes, BoardOutlineMeasuresInPlaneOffset) {
  const cv::Matx33d Rb = rot({0.3, -0.4, 0.1});
  const cv::Vec3d tb(-0.3, 0.2, 4.0);
  const cv::Vec2d lo(0, 0), hi(0.5, 0.3);
  const cv::Vec3d n(Rb(0, 2), Rb(1, 2), Rb(2, 2));
  const Plane cam = oriented(n, -n.dot(tb));
  const auto to_lidar_pt = [](const cv::Vec3d& pc) { return kTruth.R.t() * (pc - kTruth.t); };
  std::vector<cv::Vec3d> board, wall;
  for (double x = -0.1; x <= 0.6 + 1e-9; x += 0.01) {
    for (double y = -0.1; y <= 0.4 + 1e-9; y += 0.01) board.push_back(to_lidar_pt(Rb * cv::Vec3d(x, y, 0) + tb));
  }
  for (double x = -3; x <= 3; x += 0.02) {
    for (double y = -2; y <= 2; y += 0.02) wall.push_back(to_lidar_pt({x, y, 5.5}));
  }
  std::vector<cv::Vec3d> scene = board;
  scene.insert(scene.end(), wall.begin(), wall.end());

  const auto exact = board_outline(Rb, tb, lo, hi, cam, 1.0, scene, kTruth, 30);
  ASSERT_TRUE(exact.ok);
  EXPECT_LT(cv::norm(exact.offset), 0.005);

  // The extrinsic shifted 4 cm along the board's x axis: the outline moves by that shift.
  Pose shifted = kTruth;
  const cv::Vec3d along(Rb(0, 0), Rb(1, 0), Rb(2, 0));
  shifted.t += 0.04 * along;
  const auto moved = board_outline(Rb, tb, lo, hi, cam, 1.0, scene, shifted, 30);
  ASSERT_TRUE(moved.ok);
  EXPECT_NEAR(moved.offset.dot(along), 0.04, 0.005);
  EXPECT_LT(cv::norm(moved.offset - moved.offset.dot(along) * along), 0.005);

  // A board flush with a wall has no outline in the LiDAR data.
  std::vector<cv::Vec3d> flush = board;
  for (double x = -1.5; x <= 2.0; x += 0.01) {
    for (double y = -1.5; y <= 1.8; y += 0.01) flush.push_back(to_lidar_pt(Rb * cv::Vec3d(x, y, 0) + tb));
  }
  EXPECT_FALSE(board_outline(Rb, tb, lo, hi, cam, 1.0, flush, kTruth, 30).ok);
}

TEST(LidarCameraPlanes, NormalDiversity) {
  EXPECT_NEAR(normal_diversity({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}), 1.0 / std::sqrt(3.0), 1e-9);
  EXPECT_NEAR(normal_diversity({{1, 0, 0}, {0, 1, 0}, {0.7071, 0.7071, 0}}), 0.0, 1e-6);  // all in one plane
}

TEST(LidarCameraPlanes, SegmentationSeparatesBoardFromWall) {
  std::mt19937 rng(5);
  std::vector<cv::Vec3d> pts = patch({0, 0, 6}, {0, 0, -1}, 6, 3, 0.03, 0.01, rng);         // wall
  const auto floor = patch({0, 1.5, 3.5}, {0, -1, 0}, 6, 5, 0.04, 0.01, rng);               // floor
  const auto board = patch({-0.5, 0.2, 3.0}, {0.4, -0.3, -0.87}, 0.7, 0.5, 0.02, 0.01, rng);  // free-standing
  pts.insert(pts.end(), floor.begin(), floor.end());
  pts.insert(pts.end(), board.begin(), board.end());
  const auto segs = segment_planes(voxel_downsample(pts, 0.03), SegmentParams{});
  ASSERT_GE(segs.size(), 3u);
  const cv::Vec3d n = cv::Vec3d(0.4, -0.3, -0.87) / cv::norm(cv::Vec3d(0.4, -0.3, -0.87));
  const Plane truth = oriented(n, -n.dot(cv::Vec3d(-0.5, 0.2, 3.0)));
  bool found = false;
  for (const auto& s : segs) {
    if (s.plane.n.dot(truth.n) > std::cos(2.0 * CV_PI / 180) && std::abs(s.plane.d - truth.d) < 0.02 && s.points.size() > 100) {
      found = true;
    }
  }
  EXPECT_TRUE(found) << "free-standing board not segmented on its own";
}

// KI-2 translation sensitivity, cross-checked against the Python that measured it
// (scripts/kitti/ki2_layouts.py: metrics()["gain translation (added)"] / ["gain dt y"]). The layout
// below is built by the same formula in both, so the two implementations must agree to many digits;
// the reference numbers were produced by that script and are fixed here.
TEST(TranslationGain, MatchesTheScriptThatMeasuredIt) {
  const cv::Vec3d T(0.1, -0.2, 0.05);  // ki2_layouts.T: LiDAR position in the camera frame
  struct Spec { cv::Vec3d centre, normal; int m; };
  const std::vector<Spec> specs = {{{2.0, 0.3, 5.0}, {0.10, 0.20, -0.90}, 5},
                                   {{-1.5, -0.4, 8.0}, {-0.15, 0.05, -0.95}, 4},
                                   {{0.5, 0.8, 12.0}, {0.05, -0.30, -0.95}, 6}};
  std::vector<PlaneGroup> groups;
  for (const auto& sp : specs) {
    const cv::Vec3d n = sp.normal / cv::norm(sp.normal);
    PlaneGroup g;
    g.cam_plane = Plane{n, -n.dot(sp.centre)};
    cv::Vec3d ex = cv::Vec3d(0, 1, 0).cross(n);
    ex /= cv::norm(ex);
    const cv::Vec3d ey = n.cross(ex);
    for (int i = 0; i < sp.m; ++i) {
      for (int j = 0; j < sp.m; ++j) {
        const double u = -0.5 + i / (sp.m - 1.0), v = -0.35 + 0.7 * j / (sp.m - 1.0);
        g.lidar_points.push_back(sp.centre + u * ex + v * ey - T);
      }
    }
    groups.push_back(std::move(g));
  }
  ASSERT_EQ(groups[0].lidar_points.size(), 25u);
  ASSERT_EQ(groups[2].lidar_points.size(), 36u);
  const auto gain = translation_gain(groups, cv::Matx33d::eye());
  ASSERT_TRUE(gain.ok);
  EXPECT_NEAR(gain.translation, 5.252829332217, 1e-9);  // ki2_layouts.py, same layout
  EXPECT_NEAR(gain.dt_y, 1.105032556179, 1e-9);
  EXPECT_GT(gain.condition, 1.0);
  // It is a property of the layout, not of a pose error: the same boards seen from a rotated LiDAR
  // frame give the same sensitivity.
  std::vector<PlaneGroup> turned = groups;
  const cv::Matx33d R = rot({0.03, -0.02, 0.05});
  for (auto& g : turned) {
    for (auto& p : g.lidar_points) p = R.t() * p;
  }
  const auto same = translation_gain(turned, R);
  ASSERT_TRUE(same.ok);
  EXPECT_NEAR(same.translation, gain.translation, 1e-9);

  // Not computable: fewer than two boards, or a board without points.
  EXPECT_FALSE(translation_gain({groups[0]}, cv::Matx33d::eye()).ok);
  std::vector<PlaneGroup> empty_board = {groups[0], PlaneGroup{}};
  EXPECT_FALSE(translation_gain(empty_board, cv::Matx33d::eye()).ok);
}

// Boards spread in depth and tilt are less sensitive than boards crowded at one depth: the figure
// ranks layouts (KI-2 rank correlation 0.82-0.85), which is all it is reported for.
TEST(TranslationGain, CrowdedLayoutIsMoreSensitiveThanASpreadOne) {
  std::mt19937 rng(7);
  auto make = [&](const std::vector<cv::Vec3d>& centres, const std::vector<cv::Vec3d>& normals) {
    std::vector<PlaneGroup> gs;
    for (std::size_t k = 0; k < centres.size(); ++k) {
      PlaneGroup g;
      cv::Vec3d n = normals[k] / cv::norm(normals[k]);
      g.cam_plane = Plane{n, -n.dot(centres[k])};
      g.lidar_points = patch(centres[k], n, 1.0, 0.7, 0.05, 0.0, rng);
      gs.push_back(std::move(g));
    }
    return gs;
  };
  const auto crowded = make({{-1, 0, 6}, {0, 0, 6}, {1, 0, 6}, {0, 0.6, 6}},
                            {{0, 0, -1}, {0.02, 0, -1}, {-0.02, 0, -1}, {0, 0.03, -1}});
  const auto spread = make({{-2, -0.5, 3}, {0, 0.5, 7}, {2, -0.3, 12}, {0.5, 1.0, 18}},
                           {{0.5, 0.2, -1}, {-0.3, -0.4, -1}, {0.4, 0.5, -1}, {-0.5, 0.3, -1}});
  const auto gc = translation_gain(crowded, cv::Matx33d::eye());
  const auto gs = translation_gain(spread, cv::Matx33d::eye());
  ASSERT_TRUE(gc.ok);
  ASSERT_TRUE(gs.ok);
  EXPECT_GT(gc.translation, gs.translation) << "crowded " << gc.translation << " vs spread " << gs.translation;
}

// The reported figure must never move an outcome, and a run made before algorithm 1.5 must still
// validate: it keeps every other check and says why the figure is absent.
TEST(TranslationSensitivityRow, ReportsAFigureAndDecidesNothing) {
  Registry reg;
  register_builtin(reg);
  const auto validator = reg.validator(kValidatorId);
  ASSERT_TRUE(validator);
  const auto info = make_info();

  // Diagnostics of a good run, as algorithm 1.4 recorded them (no translation_gain).
  Json d = {{"boards_with_points", 9},        {"boards_detected", 9},
            {"residual_rms_m", 0.01},         {"residual_points", 900},
            {"normal_diversity", 0.4},        {"translation_std_m", 0.004},
            {"lobo_evaluated", 9},            {"lobo_max_rms_m", 0.02},
            {"distance_scale", 1.001},        {"normal_agreement_held_out_median_deg", 0.6},
            {"normal_agreement_held_out_boards", 9}, {"board_outline_offset_m", 0.007},
            {"board_outline_boards", 6},      {"rotation_from", "point_to_plane"}};

  model::Task task;
  task.id = "task-1";
  task.kind = "lidar_camera";
  const auto validate_with = [&](const Json& diagnostics) {
    model::Run run;
    run.id = "run-1";
    run.task_id = task.id;
    run.kind = "lidar_camera";
    run.algorithm_id = kAlgorithmId;
    run.algorithm_version = "1.4.0";
    run.status = model::RunStatus::Succeeded;
    run.diagnostics = diagnostics;
    CancelToken never;
    const ValidationContext ctx{run, {}, task, model::ValidationMode::Acceptance, {}, {}, never};
    return validator->validate(ctx);
  };
  const auto row_of = [](const ValidationOutput& out) {
    const model::CheckResult* r = nullptr;
    for (const auto& c : out.checks) {
      if (c.id == "translation_sensitivity") r = &c;
    }
    return r;
  };
  // The outcome with the row and the outcome without it, for every case.
  const auto outcome_without_row = [](const ValidationOutput& out) {
    std::vector<model::CheckResult> rest;
    for (const auto& c : out.checks) {
      if (c.id != "translation_sensitivity") rest.push_back(c);
    }
    return model::compute_outcome(rest);
  };

  {  // 1.4 run: the figure is absent and said to be absent; nothing else changes.
    const auto out = validate_with(d);
    const auto* row = row_of(out);
    ASSERT_NE(row, nullptr);
    EXPECT_TRUE(model::is_information(*row));
    EXPECT_EQ(model::status_text(*row), "information");
    EXPECT_TRUE(row->value.is_null());
    EXPECT_NE(row->reason.find("algorithm < 1.5.0"), std::string::npos) << row->reason;
    EXPECT_EQ(model::compute_outcome(out.checks), outcome_without_row(out));
  }
  {  // 1.5 run: the figure is reported, and the outcome is the same as without the row.
    Json with = d;
    with["translation_gain"] = 5.81;
    with["translation_gain_dt_y"] = 4.9;
    with["translation_gain_boards"] = 9;
    const auto out = validate_with(with);
    const auto* row = row_of(out);
    ASSERT_NE(row, nullptr);
    EXPECT_TRUE(model::is_information(*row));
    EXPECT_DOUBLE_EQ(row->value.get<double>(), 5.81);
    EXPECT_TRUE(row->threshold.is_null());
    EXPECT_TRUE(row->comparator.empty());
    EXPECT_NE(row->reason.find("5.8 cm of translation"), std::string::npos) << row->reason;
    EXPECT_NE(row->reason.find("not a measurement of this result's error"), std::string::npos) << row->reason;
    EXPECT_NE(row->reason.find("a small one does not make it accurate"), std::string::npos) << row->reason;
    EXPECT_EQ(model::compute_outcome(out.checks), outcome_without_row(out));
  }
  {  // An estimator KI-2 did not measure: the reason says so instead of a figure.
    Json other = d;
    other["rotation_from"] = "board_normals";
    other["translation_gain_not_computed"] = "measured only for rotation_from = point_to_plane with board_weighting = equal and fit_scale = true; this run used rotation_from = board_normals";
    const auto out = validate_with(other);
    const auto* row = row_of(out);
    ASSERT_NE(row, nullptr);
    EXPECT_TRUE(model::is_information(*row));
    EXPECT_TRUE(row->value.is_null());
    EXPECT_NE(row->reason.find("board_normals"), std::string::npos) << row->reason;
    EXPECT_EQ(model::compute_outcome(out.checks), outcome_without_row(out));
  }
  {  // A failing run stays failed, and the row is still only information.
    Json bad = d;
    bad["residual_rms_m"] = 0.5;  // violates the Required residual_rms
    bad["translation_gain"] = 900.0;
    bad["translation_gain_boards"] = 9;
    const auto out = validate_with(bad);
    EXPECT_EQ(model::compute_outcome(out.checks), model::Outcome::Failed);
    EXPECT_EQ(model::compute_outcome(out.checks), outcome_without_row(out));
    EXPECT_TRUE(model::is_information(*row_of(out)));
  }
  // The spec itself: Advisory, no threshold, no comparator, not adjustable.
  const CheckSpec* spec = find_check(info, "translation_sensitivity");
  ASSERT_NE(spec, nullptr);
  EXPECT_EQ(spec->check_class, model::CheckClass::Advisory);
  EXPECT_TRUE(spec->default_threshold.is_null());
  EXPECT_TRUE(spec->comparator.empty());
  EXPECT_FALSE(spec->threshold_adjustable);
}

}  // namespace
}  // namespace mscal::algorithms::lidar_camera

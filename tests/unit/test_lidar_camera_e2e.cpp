// LiDAR-camera end to end on a synthetic scene with a known T_cam_lidar (synthetic evidence):
// intrinsics adopted from a separate rendered dataset, then lidar_camera on a kitti_raw-layout
// dataset (rendered multi-board image + LiDAR points sampled on the scene, 1 cm noise).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "lidar_camera_scene.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/lidar_camera_capture.hpp"
#include "mscal/engine/workflow.hpp"
#include "mscal/engine/evidence.hpp"

namespace mscal::engine {
namespace {

using model::Outcome;
using model::RunStatus;
using model::ValidationMode;

double angle_deg(const cv::Matx33d& a, const cv::Matx33d& b) {
  return std::acos(std::clamp((cv::trace(a.t() * b) - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / CV_PI;
}

cv::Matx33d mat(const model::Json& j) {
  cv::Matx33d R;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) R(r, c) = j[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)].get<double>();
  }
  return R;
}

class LidarCameraE2E : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_lc_" + new_id("t"));
    // Intrinsics data: one board, 30 poses, same K and resolution as the scene.
    const fs::path intr = base_ / "intrinsics";
    fs::create_directories(intr);
    // Board positions spread over the wide image (random_poses keeps the board near the centre).
    std::vector<testing::Pose> poses = testing::random_poses(30, 8 * 0.03, 5 * 0.03, 11);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      poses[i].tvec += cv::Vec3d(0.35 * (static_cast<double>(i % 5) - 2.0) / 2.0, 0.2 * (static_cast<double>((i / 5) % 3) - 1.0), 0.1);
    }
    testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, scene_.K, scene_.size);  // corners reach the image edges (radial_coverage)
    for (std::size_t i = 0; i < poses.size(); ++i) {
      char name[32];
      std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 50000000);
      cv::imwrite((intr / name).string(), testing::render_checkerboard(scene_.K, poses[i], 6, 9, 0.03, scene_.size));
    }
    scene_.write_kitti_raw(base_ / "scene", 0.01, 7);

    auto e = Engine::create_workspace(base_ / "ws", "lidar-camera", model::WorkspaceKind::Project);
    ASSERT_TRUE(e.ok()) << e.error().to_string();
    engine_ = std::move(e).value();
    ASSERT_TRUE(engine_->add_sensor("cam0", model::SensorRole::Camera).ok());
    ASSERT_TRUE(engine_->add_sensor("lidar0", model::SensorRole::Lidar).ok());

    DatasetImport di;
    di.path = intr;
    di.reader = "image_folder";
    di.bindings["images"] = "cam0";
    auto d = engine_->import_dataset(di);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {d.value().id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.settings["max_detect_frames"] = 0;
    auto t = engine_->create_task(spec);
    ASSERT_TRUE(t.ok()) << t.error().to_string();
    const auto run = engine_->start_run(t.value().id).value()->wait().value();
    ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
    auto v = engine_->validate(run.id, ValidationMode::Acceptance);
    ASSERT_TRUE(v.ok());
    for (const auto& c : v.value().checks) {
      if (c.status != model::CheckStatus::Passed) std::cout << "intrinsics check " << c.id << ": " << c.value << " " << c.reason << "\n";
    }
    ASSERT_EQ(v.value().outcome, Outcome::Passed);
    ASSERT_TRUE(engine_->adopt(v.value().id, "tester").ok());

    DatasetImport ds;
    ds.path = base_ / "scene";
    ds.reader = "kitti_raw";
    ds.bindings["image_00"] = "cam0";
    ds.bindings["velodyne_points"] = "lidar0";
    auto s = engine_->import_dataset(ds);
    ASSERT_TRUE(s.ok()) << s.error().to_string();
    scene_dataset_ = s.value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }

  model::Run run_lidar_camera(const model::Json& prior, const model::Json& extra = model::Json::object(),
                              const std::string& dataset = "", const std::string& intrinsics_set = "") {
    TaskSpec spec;
    spec.kind = "lidar_camera";
    spec.sensors = {"cam0", "lidar0"};
    spec.dataset_ids = {dataset.empty() ? scene_dataset_ : dataset};
    spec.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", scene_.square}};
    if (!prior.is_null()) spec.settings["initial_T_cam_lidar"] = prior;
    for (auto it = extra.begin(); it != extra.end(); ++it) spec.settings[it.key()] = it.value();
    if (!intrinsics_set.empty()) spec.input_sources["intrinsics"] = intrinsics_set;
    auto t = engine_->create_task(spec);
    EXPECT_TRUE(t.ok()) << (t.ok() ? "" : t.error().to_string());
    auto h = engine_->start_run(t.value().id);
    EXPECT_TRUE(h.ok()) << (h.ok() ? "" : h.error().to_string());
    return h.value()->wait().value();
  }

  void expect_truth(const model::Run& run) {
    ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
    const auto& T = run.result["T_cam_lidar"];
    const cv::Matx33d R = mat(T["rotation"]);
    const cv::Vec3d t(T["translation"][0].get<double>(), T["translation"][1].get<double>(), T["translation"][2].get<double>());
    const auto& d = run.diagnostics;
    std::cout << "rotation error " << angle_deg(R, scene_.R) << " deg, translation error " << cv::norm(t - scene_.t) * 100
              << " cm, boards " << d["boards_with_points"] << "/" << d["boards_detected"] << ", rms " << d["residual_rms_m"]
              << ", scale " << d["distance_scale"] << ", normal agreement " << d["normal_agreement_held_out_median_deg"]
              << " deg (median), lobo max " << d["lobo_max_rms_m"] << ", board outline " << d["board_outline_offset_m"]
              << " m over " << d["board_outline_boards"] << " boards\n";
    EXPECT_LT(angle_deg(R, scene_.R), 0.3);
    // Advisory board outline: equal borders in the synthetic scene, so near 0 at the right extrinsic
    // (regression guard, not an acceptance tolerance).
    EXPECT_GE(d["board_outline_boards"].get<int>(), 2);
    EXPECT_LT(d["board_outline_offset_m"].get<double>(), 0.02);
    EXPECT_LT(cv::norm(t - scene_.t), 0.02);
    EXPECT_NEAR(d["distance_scale"].get<double>(), 1.0, 0.005);
    auto v = engine_->validate(run.id, ValidationMode::Acceptance);
    ASSERT_TRUE(v.ok()) << v.error().to_string();
    ASSERT_EQ(v.value().outcome, Outcome::Passed);
    // Adopted and exported formally, with the extrinsic YAML.
    ASSERT_TRUE(engine_->adopt(v.value().id, "tester").ok());
    std::string slot;
    for (const auto& s : engine_->active_slots(true)) {
      if (s.active.run_id == run.id) slot = s.slot_key;
    }
    ASSERT_FALSE(slot.empty());
    ExportOptions opts;
    opts.out_dir = base_ / ("export_" + run.id);
    auto ex = engine_->export_slot(slot, opts);
    ASSERT_TRUE(ex.ok()) << ex.error().to_string();
    EXPECT_TRUE(ex.value().formal);
    EXPECT_TRUE(fs::exists(opts.out_dir / "lidar_camera.yaml"));
    // A formal export still carries what a passed validation of this kind does not establish.
    std::ifstream doc_in(opts.out_dir / "calibration.json");
    const auto doc = model::Json::parse(doc_in);
    EXPECT_NE(doc.value("caution", "").find("not formally accepted"), std::string::npos);
    std::ifstream html_in(opts.out_dir / "report.html");
    const std::string html((std::istreambuf_iterator<char>(html_in)), std::istreambuf_iterator<char>());
    EXPECT_NE(html.find("Caution"), std::string::npos);
    EXPECT_NE(html.find("accuracy not formally accepted"), std::string::npos);  // in the banner, not only below it
    // Never represented as accuracy-accepted (2026-10-29): the validation record, every export file and
    // the outcome text carry the limitation; research use (adopt, export) stays possible.
    EXPECT_EQ(v.value().data["accuracy_acceptance"]["status"], "not_accepted");
    EXPECT_EQ(doc["accuracy_acceptance"]["status"], "not_accepted");
    EXPECT_EQ(doc["status"], "candidate");  // owner 2026-11-04: candidate, never formal (schema v3)
    EXPECT_EQ(doc["accuracy_acceptance"]["result_class"], "candidate");
    EXPECT_FALSE(ex.value().accuracy_limitation.empty());
    // KI-2 translation sensitivity (algorithm/validator 1.5): reported for information only. It must
    // state a figure, decide nothing, and raise no warning; the outcome above is unchanged by it.
    ASSERT_TRUE(d.contains("translation_gain")) << d.value("translation_gain_not_computed", "missing");
    EXPECT_GT(d["translation_gain"].get<double>(), 0.0);
    EXPECT_TRUE(std::isfinite(d["translation_gain"].get<double>()));
    EXPECT_GE(d["translation_gain_boards"].get<int>(), 3);
    const model::CheckResult* sens = nullptr;
    for (const auto& c : v.value().checks) {
      if (c.id == "translation_sensitivity") sens = &c;
    }
    ASSERT_NE(sens, nullptr) << "the validator reports no translation-sensitivity row";
    EXPECT_EQ(sens->check_class, model::CheckClass::Advisory);
    EXPECT_TRUE(sens->threshold.is_null()) << "a reported figure must carry no threshold";
    EXPECT_TRUE(sens->comparator.empty()) << "a reported figure must carry no comparator";
    EXPECT_TRUE(sens->value.is_number());
    EXPECT_TRUE(model::is_information(*sens));
    EXPECT_EQ(model::status_text(*sens), "information");
    EXPECT_NE(sens->reason.find("not a measurement of this result's error"), std::string::npos) << sens->reason;
    // The whole sentence, so a reason buffer too small for it fails here rather than in a report.
    EXPECT_NE(sens->reason.find("a small one does not make it accurate"), std::string::npos) << sens->reason;
    std::cout << "translation sensitivity: " << sens->value.get<double>() << " " << sens->unit << " ["
              << model::status_text(*sens) << "] " << sens->reason << "\n";
    EXPECT_NE(html.find(">information<"), std::string::npos) << "the HTML report does not show it as information";
    EXPECT_NE(outcome_text(*engine_, v.value()).find("accuracy not formally accepted"), std::string::npos);
    for (const char* f : {"calib_velo_to_cam.txt", "lidar_camera.yaml"}) {
      std::ifstream in(opts.out_dir / f);
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      EXPECT_TRUE(text.find("accuracy_acceptance: not_accepted") != std::string::npos ||
                  text.find("ACCURACY NOT FORMALLY ACCEPTED") != std::string::npos)
          << f << ":\n" << text;
    }
    EXPECT_FALSE(engine_->preview_adopt(v.value().id).value().caution.empty());  // the adopt dialog shows it
    // The candidate export (schema v3) imports back and keeps the limitation; so does a v2 file (status
    // formal_checks_only, written before 2026-11-04).
    EXPECT_EQ(doc["schema"], "mscal.calibration_export.v3");
    {
      model::Json v2 = doc;
      v2["schema"] = "mscal.calibration_export.v2";
      v2["status"] = "formal_checks_only";
      v2["accuracy_acceptance"].erase("result_class");
      std::ofstream(base_ / "calibration_v2.json") << v2.dump(2);
      ParameterImport old;
      old.kind = "lidar_camera";
      old.sensors = run.sensors;
      old.file = base_ / "calibration_v2.json";
      old.format = "auto";
      old.source_type = "prior_system";
      auto r2 = engine_->import_parameters(old);
      ASSERT_TRUE(r2.ok()) << r2.error().to_string();
      EXPECT_EQ(r2.value().frames["accuracy_acceptance"]["status"], "not_accepted");
    }
    ParameterImport pi;
    pi.kind = "lidar_camera";
    pi.sensors = run.sensors;
    pi.file = opts.out_dir / "calibration.json";
    pi.format = "auto";
    pi.source_type = "prior_system";
    auto imported = engine_->import_parameters(pi);
    ASSERT_TRUE(imported.ok()) << imported.error().to_string();
    EXPECT_EQ(imported.value().source.format, "mscal_json");
    EXPECT_EQ(imported.value().frames["accuracy_acceptance"]["status"], "not_accepted");
    // Result viewer: per-board table, board distances, the overlay image and the caution.
    auto ev = result_evidence(*engine_, run.id);
    ASSERT_TRUE(ev.ok()) << ev.error().to_string();
    EXPECT_FALSE(ev.value().caution.empty());
    ASSERT_FALSE(ev.value().tables.empty());
    EXPECT_EQ(ev.value().tables[0].rows.size(), run.diagnostics["boards"].size());
    ASSERT_FALSE(ev.value().plots.empty());
    EXPECT_EQ(ev.value().plots[0].title, "Board distances");
  }

  testing::LidarCameraScene scene_;
  fs::path base_;
  std::unique_ptr<Engine> engine_;
  std::string scene_dataset_;
};

TEST_F(LidarCameraE2E, RecoversKnownExtrinsicFromDefaultPrior) { expect_truth(run_lidar_camera(nullptr)); }

TEST_F(LidarCameraE2E, RecoversKnownExtrinsicFromPerturbedPrior) {
  cv::Matx33d dR;
  cv::Rodrigues(cv::Vec3d(0.05, 0.05, -0.03), dR);  // ~4.5 deg
  const cv::Matx33d R = dR * scene_.R;
  const cv::Vec3d t = scene_.t + cv::Vec3d(0.15, -0.1, 0.1);
  model::Json prior = {{"rotation", {{R(0, 0), R(0, 1), R(0, 2)}, {R(1, 0), R(1, 1), R(1, 2)}, {R(2, 0), R(2, 1), R(2, 2)}}},
                       {"translation", {t[0], t[1], t[2]}}};
  expect_truth(run_lidar_camera(prior));
}

// LiDAR ranges 1.4% too long (as the camera/LiDAR scale mismatch seen on KITTI): the rigid model
// is biased; fit_scale recovers the extrinsic (t scales with the ranges: t = k t_true) and k.
TEST_F(LidarCameraE2E, FreeScaleFitAbsorbsRangeScaleError) {
  const double k = 1.014;
  scene_.write_kitti_raw(base_ / "scene_scaled", 0.01, 7, k);
  DatasetImport ds;
  ds.path = base_ / "scene_scaled";
  ds.reader = "kitti_raw";
  ds.bindings["image_00"] = "cam0";
  ds.bindings["velodyne_points"] = "lidar0";
  auto d = engine_->import_dataset(ds);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  const auto error = [&](const model::Run& run, const cv::Vec3d& t_true) {
    const cv::Matx33d R = mat(run.result["T_cam_lidar"]["rotation"]);
    const auto& tj = run.result["T_cam_lidar"]["translation"];
    const cv::Vec3d t(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>());
    return std::make_pair(angle_deg(R, scene_.R), cv::norm(t - t_true));
  };
  const auto rigid = run_lidar_camera(nullptr, {{"fit_scale", false}}, d.value().id);
  ASSERT_EQ(rigid.status, RunStatus::Succeeded) << rigid.message;
  const auto free = run_lidar_camera(nullptr, {{"fit_scale", true}}, d.value().id);
  ASSERT_EQ(free.status, RunStatus::Succeeded) << free.message;
  const auto [r_rot, r_t] = error(rigid, scene_.t);
  const auto [f_rot, f_t] = error(free, k * scene_.t);
  std::cout << "range scale " << k << ": rigid " << r_rot << " deg / " << r_t * 100 << " cm; free scale " << f_rot
            << " deg / " << f_t * 100 << " cm, s = " << free.result["distance_scale_applied"] << "\n";
  EXPECT_EQ(free.result["scale_model"], "free_scale");
  EXPECT_NEAR(free.result["distance_scale_applied"].get<double>(), k, 0.004);
  EXPECT_LT(f_rot, 0.3);
  EXPECT_LT(f_t, 0.02);
  EXPECT_GT(r_t, f_t);  // the rigid model is biased by the scale error
  auto v = engine_->validate(free.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok());
  EXPECT_EQ(v.value().outcome, Outcome::Passed);  // |1 - s| = 1.4% < 2%
}

// rotation_from = point_to_plane vs board_normals on the same scenes (synthetic evidence, printed
// for docs/evidence/lidar_camera.md): the dense default scene, a 1.4% range-scale error, and a
// KITTI-like ring scan (64 beams, 2 cm range noise; the upper boards are above the top beam), two
// noise seeds each. The renderer's exact K is bound as an external parameter set, so the numbers
// measure the extrinsic method alone: with intrinsics calibrated from rendered images the ranking
// changed between x86/OpenCV 4.5.4 and ARM64/OpenCV 4.8.0 (intrinsics error dominated).
TEST_F(LidarCameraE2E, RotationSourcesCompared) {
  const fs::path calib = base_ / "true_K.txt";
  std::ofstream(calib) << "S_00: 1280 720\nK_00: 600 0 640 0 600 360 0 0 1\nD_00: 0 0 0 0 0\n";
  ParameterImport pi;
  pi.kind = "camera_intrinsics";
  pi.sensors = {"cam0"};
  pi.file = calib;
  pi.format = "kitti_cam_to_cam";
  pi.selector = "00";
  pi.source_type = "manual";
  pi.description = "renderer intrinsics (exact)";
  auto par = engine_->import_parameters(pi);
  ASSERT_TRUE(par.ok()) << par.error().to_string();
  struct Case {
    const char* name;
    double noise, k;
    bool rings;
  };
  const Case cases[] = {{"dense", 0.01, 1.0, false}, {"dense, ranges x1.014", 0.01, 1.014, false}, {"rings, 2 cm", 0.02, 1.0, true}};
  int idx = 0;
  std::map<std::string, std::pair<double, double>> worst;  // method -> worst (rotation deg, |dt| m)
  for (const auto& c : cases) {
   for (const unsigned seed : {7u, 21u}) {
    const fs::path dir = base_ / ("cmp_" + std::to_string(idx++));
    scene_.write_kitti_raw(dir, c.noise, seed, c.k, c.rings);
    DatasetImport ds;
    ds.path = dir;
    ds.reader = "kitti_raw";
    ds.bindings["image_00"] = "cam0";
    ds.bindings["velodyne_points"] = "lidar0";
    auto d = engine_->import_dataset(ds);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    for (const char* method : {"point_to_plane", "board_normals"}) {
      const auto run = run_lidar_camera(nullptr, {{"rotation_from", method}}, d.value().id, par.value().id);
      ASSERT_EQ(run.status, RunStatus::Succeeded) << c.name << " " << method << ": " << run.message;
      const cv::Matx33d R = mat(run.result["T_cam_lidar"]["rotation"]);
      const auto& tj = run.result["T_cam_lidar"]["translation"];
      const cv::Vec3d dt = cv::Vec3d(tj[0].get<double>(), tj[1].get<double>(), tj[2].get<double>()) - c.k * scene_.t;
      const auto& dg = run.diagnostics;
      auto& w = worst[method];
      w = {std::max(w.first, angle_deg(R, scene_.R)), std::max(w.second, cv::norm(dt))};
      auto v = engine_->validate(run.id, ValidationMode::Acceptance);
      ASSERT_TRUE(v.ok());
      std::printf("%-22s seed %2u %-15s rot %.3f deg  dt x %+.2f y %+.2f z %+.2f cm  boards %d  normals in/held-out %.2f/%s deg  %s\n",
                  c.name, seed, method, angle_deg(R, scene_.R), dt[0] * 100, dt[1] * 100, dt[2] * 100,
                  dg["boards_with_points"].get<int>(), dg.value("normal_agreement_in_sample_median_deg", -1.0),
                  dg.contains("normal_agreement_held_out_median_deg") ? dg["normal_agreement_held_out_median_deg"].dump().substr(0, 5).c_str() : "-",
                  model::to_string(v.value().outcome).c_str());
      for (const auto& ch : v.value().checks) {
        if (ch.status != model::CheckStatus::Passed && ch.check_class != model::CheckClass::Advisory) {
          std::printf("    %s %s %s\n", ch.id.c_str(), model::to_string(ch.status).c_str(), ch.reason.c_str());
        }
      }
    }
   }
  }
  for (const auto& [method, w] : worst) std::printf("worst %-15s rot %.3f deg  |dt| %.2f cm\n", method.c_str(), w.first, w.second * 100);
  // Regression guards (not acceptance tolerances; no ranking between the methods is asserted).
  // Observed worst on x86 / OpenCV 4.5.4, 2026-10-22: point_to_plane 0.23 deg / 1.7 cm,
  // board_normals 0.50 deg / 5.1 cm.
  EXPECT_LT(worst["point_to_plane"].first, 0.4);
  EXPECT_LT(worst["point_to_plane"].second, 0.03);
  EXPECT_LT(worst["board_normals"].first, 0.8);
  EXPECT_LT(worst["board_normals"].second, 0.08);
}

// Intrinsics from an external parameter set (KITTI calib_cam_to_cam format) instead of the Active
// result: bound with source "external", provenance kept, same answer.
TEST_F(LidarCameraE2E, ExternalIntrinsicsInput) {
  const fs::path calib = base_ / "calib_cam_to_cam.txt";
  std::ofstream(calib) << "calib_time: 09-Jan-2012 13:57:47\ncorner_dist: 1.000000e-01\nS_00: 1280 720\n"
                          "K_00: 600 0 640 0 600 360 0 0 1\nD_00: 0 0 0 0 0\n";
  ParameterImport pi;
  pi.kind = "camera_intrinsics";
  pi.sensors = {"cam0"};
  pi.file = calib;
  pi.format = "kitti_cam_to_cam";
  pi.selector = "00";
  pi.source_type = "reference_dataset";
  pi.description = "renderer intrinsics";
  auto par = engine_->import_parameters(pi);
  ASSERT_TRUE(par.ok()) << par.error().to_string();
  EXPECT_EQ(par.value().source.format, "kitti_cam_to_cam");
  EXPECT_EQ(par.value().source.file_sha256.size(), 64u);
  EXPECT_TRUE(par.value().frames.contains("image"));
  EXPECT_EQ(par.value().values["intrinsics"]["fx"], 600.0);

  // A set of another kind cannot be bound as intrinsics.
  const fs::path velo = base_ / "calib_velo_to_cam.txt";
  std::ofstream(velo) << "R: 0 -1 0 0 0 -1 1 0 0\nT: 0 0 0\n";
  ParameterImport pv = pi;
  pv.kind = "lidar_camera";
  pv.sensors = {"cam0", "lidar0"};
  pv.file = velo;
  pv.format = "kitti_velo_to_cam";
  auto vpar = engine_->import_parameters(pv);
  ASSERT_TRUE(vpar.ok()) << vpar.error().to_string();
  TaskSpec bad;
  bad.kind = "lidar_camera";
  bad.sensors = {"cam0", "lidar0"};
  bad.dataset_ids = {scene_dataset_};
  bad.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", scene_.square}};
  bad.input_sources["intrinsics"] = vpar.value().id;
  EXPECT_FALSE(engine_->create_task(bad).ok());

  TaskSpec spec = bad;
  spec.input_sources["intrinsics"] = par.value().id;
  auto t = engine_->create_task(spec);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  const auto run = engine_->start_run(t.value().id).value()->wait().value();
  ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
  ASSERT_EQ(run.inputs.size(), 1u);
  EXPECT_EQ(run.inputs[0].source, "external");
  EXPECT_EQ(run.inputs[0].external_id, par.value().id);
  EXPECT_TRUE(run.inputs[0].slot_key.empty());
  const cv::Matx33d R = mat(run.result["T_cam_lidar"]["rotation"]);
  EXPECT_LT(angle_deg(R, scene_.R), 0.3);
  // The export carries the input's source and frames.
  auto v = engine_->validate(run.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  // External intrinsics have no validated area of use (addendum 5, as camera-IMU): Inconclusive, never Passed.
  EXPECT_EQ(run.diagnostics["intrinsics_area_of_use"]["source"], "none");
  EXPECT_EQ(v.value().outcome, Outcome::Inconclusive);
  for (const auto& c : v.value().checks) {
    if (c.id == "intrinsics_area_of_use") {
      EXPECT_EQ(c.status, model::CheckStatus::Skipped);
      EXPECT_NE(c.reason.find("no validated area of use"), std::string::npos) << c.reason;
    }
  }
  ExportOptions opts;
  opts.out_dir = base_ / "export_external";
  auto ex = engine_->export_run(run.id, v.value().id, opts);
  ASSERT_TRUE(ex.ok()) << ex.error().to_string();
  std::ifstream in(opts.out_dir / "calibration.json");
  const auto doc = model::Json::parse(in);
  const auto& input = doc["provenance"]["inputs"][0];
  EXPECT_EQ(input["source"], "external");
  EXPECT_EQ(input["parameter_set"]["source"]["format"], "kitti_cam_to_cam");
  EXPECT_EQ(input["parameter_set"]["source"]["type"], "reference_dataset");
  EXPECT_TRUE(input["parameter_set"]["frames"].contains("image"));
}

// Area of use of the Active intrinsics (benchmark_plan.md addendum 5): narrowed by the task, corners beyond it are
// left out before the boards are posed; boards with fewer than 12 corners left are not posed; the result keeps the
// known answer; too narrow an area leaves too few boards and the run says so.
TEST_F(LidarCameraE2E, BoardsWithinTheIntrinsicsAreaOfUse) {
  const auto full = run_lidar_camera(nullptr);
  ASSERT_EQ(full.status, RunStatus::Succeeded) << full.message;
  const auto& fa = full.diagnostics["intrinsics_area_of_use"];
  EXPECT_EQ(fa["source"], "validated");
  EXPECT_EQ(fa["corners_excluded"], 0);
  EXPECT_EQ(fa["unit"], "boards");
  ASSERT_TRUE(full.inputs[0].area_of_use.is_object());

  const auto narrow = run_lidar_camera(nullptr, {{"intrinsics_area_px", 330.0}});
  ASSERT_EQ(narrow.status, RunStatus::Succeeded) << narrow.message;
  const auto& a = narrow.diagnostics["intrinsics_area_of_use"];
  std::cout << "area 330 px: corners " << a["corners_used"] << " used, " << a["corners_excluded"] << " excluded; boards "
            << a["views_posed"] << " of " << a["views_posed_without_area"] << " posed\n";
  EXPECT_EQ(a["source"], "validated, narrowed by the task");
  EXPECT_GT(a["corners_excluded"].get<int>(), 0);
  EXPECT_GT(a["views_excluded"].get<int>(), 0);
  EXPECT_LE(a["max_corner_radius_used_px"].get<double>(), 330.0);
  const cv::Matx33d R = mat(narrow.result["T_cam_lidar"]["rotation"]);
  const cv::Vec3d t(narrow.result["T_cam_lidar"]["translation"][0].get<double>(), narrow.result["T_cam_lidar"]["translation"][1].get<double>(),
                    narrow.result["T_cam_lidar"]["translation"][2].get<double>());
  std::cout << "area 330 px: rotation error " << angle_deg(R, scene_.R) << " deg, translation error " << cv::norm(t - scene_.t) * 100 << " cm\n";
  EXPECT_LT(angle_deg(R, scene_.R), 0.5);
  EXPECT_LT(cv::norm(t - scene_.t), 0.05);
  // The LiDAR side is unchanged: each kept board selects its LiDAR points over its whole detected extent (only the
  // camera pose uses fewer corners), so the per-board point counts agree with the full run within PnP differences.
  std::map<int, int> full_points;
  for (const auto& b : full.diagnostics["boards"]) full_points[b["board"].get<int>()] = b.value("lidar_points", 0);
  for (const auto& b : narrow.diagnostics["boards"]) {
    const int n = b.value("lidar_points", 0), f = full_points[b["board"].get<int>()];
    EXPECT_NEAR(n, f, 0.1 * f + 5) << "board " << b["board"];
  }
  auto v = engine_->validate(narrow.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  bool area_passed = false;
  for (const auto& c : v.value().checks) area_passed |= c.id == "intrinsics_area_of_use" && c.status == model::CheckStatus::Passed;
  EXPECT_TRUE(area_passed);
  EXPECT_EQ(v.value().data["accuracy_acceptance"]["status"], "not_accepted");  // still a candidate result only
  // The review session (GUI "Review recording…") poses the boards as the run does within the area.
  {
    model::Json settings = {{"target", {{"type", "checkerboard_set"}, {"square_size_m", scene_.square}}}, {"intrinsics_area_px", 330.0}};
    std::string cam_id;
    for (const auto& sn : engine_->store().workspace().sensors) {
      if (sn.name == "cam0") cam_id = sn.id;
    }
    auto rs = LidarCameraCaptureSession::open(*engine_, scene_dataset_, "image_00", "velodyne_points", settings, cam_id, {});
    ASSERT_TRUE(rs.ok()) << rs.error().to_string();
    for (std::size_t i = 0; i < rs.value()->frame_count(); ++i) ASSERT_TRUE(rs.value()->frame(i).ok());
    const auto st = rs.value()->status();
    EXPECT_EQ(st.area_source, "validated, narrowed by the task");
    EXPECT_EQ(st.area_radius_px, 330.0);
    EXPECT_EQ(st.boards, a["views_posed"].get<std::size_t>());
    EXPECT_EQ(st.boards_lost_to_area, a["views_excluded"].get<std::size_t>());
    std::size_t beyond = 0;
    const auto best = rs.value()->frame(st.best_frame);  // named: a range-for over a part of a temporary outlives it
    ASSERT_TRUE(best.ok());
    for (const auto& b : best.value().boards) beyond += b.corners.size() >= 12 ? b.corners_beyond : 0;
    EXPECT_EQ(beyond, a["corners_excluded"].get<std::size_t>());
  }

  const auto tiny = run_lidar_camera(nullptr, {{"intrinsics_area_px", 120.0}});
  EXPECT_NE(tiny.status, RunStatus::Succeeded);
  EXPECT_NE(tiny.message.find("area of use"), std::string::npos) << tiny.message;
}

}  // namespace
}  // namespace mscal::engine

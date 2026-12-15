// External parameter interchange: every kind's export imports back (round trip) with the same values,
// frames, units and time-offset sign, through its named format and through "auto"; reference files from
// other tools (Kalibr, KITTI) import with their published values. Synthetic records; reference-file
// tests need MSCAL_DATASETS.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {
namespace {

using model::Json;
using model::RunStatus;

void write_text(const fs::path& p, const std::string& text) {
  fs::create_directories(p.parent_path());
  std::ofstream(p) << text;
}

Json transform(const cv::Vec3d& rvec, const cv::Vec3d& t) {
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);
  Json rot = Json::array();
  for (int r = 0; r < 3; ++r) rot.push_back({R(r, 0), R(r, 1), R(r, 2)});
  return {{"rotation", rot}, {"translation", {t[0], t[1], t[2]}}};
}

// p_to = R p_from + t of a JSON transform.
cv::Vec3d apply(const Json& T, const cv::Vec3d& p) {
  cv::Vec3d out;
  for (std::size_t r = 0; r < 3; ++r) {
    out[static_cast<int>(r)] = T["translation"][r].get<double>();
    for (std::size_t c = 0; c < 3; ++c) out[static_cast<int>(r)] += T["rotation"][r][c].get<double>() * p[static_cast<int>(c)];
  }
  return out;
}

void expect_same_transform(const Json& a, const Json& b, const std::string& what) {
  for (std::size_t r = 0; r < 3; ++r) {
    EXPECT_NEAR(a["translation"][r].get<double>(), b["translation"][r].get<double>(), 1e-12) << what;
    for (std::size_t c = 0; c < 3; ++c) EXPECT_NEAR(a["rotation"][r][c].get<double>(), b["rotation"][r][c].get<double>(), 1e-12) << what;
  }
  const cv::Vec3d p(0.31, -1.7, 4.2);  // the direction: the same point maps to the same place
  EXPECT_LT(cv::norm(apply(a, p) - apply(b, p)), 1e-11) << what;
}

void expect_same_camera(const Json& a, const Json& b, const std::string& what) {
  EXPECT_EQ(a["model"], b["model"]) << what;
  EXPECT_EQ(a["width"], b["width"]) << what;
  EXPECT_EQ(a["height"], b["height"]) << what;
  for (const char* k : {"fx", "fy", "cx", "cy"}) EXPECT_NEAR(a["intrinsics"][k].get<double>(), b["intrinsics"][k].get<double>(), 1e-9) << what << " " << k;
  const auto da = a["distortion"]["coefficients"].get<std::vector<double>>();
  const auto db = b["distortion"]["coefficients"].get<std::vector<double>>();
  ASSERT_EQ(da.size(), db.size()) << what;
  for (std::size_t i = 0; i < da.size(); ++i) EXPECT_NEAR(da[i], db[i], 1e-15) << what << " d" << i;
  EXPECT_EQ(a["distortion"]["model"], b["distortion"]["model"]) << what;
}

Json camera(const std::string& model, std::vector<double> dist) {
  const bool equi = model == "pinhole-equi";
  return {{"model", model}, {"width", 1024}, {"height", 768},
          {"intrinsics", {{"fx", 612.3456789012345}, {"fy", 611.9876543210987}, {"cx", 511.123456789}, {"cy", 383.987654321}}},
          {"distortion", {{"model", equi ? "equidistant" : "radtan"}, {"coefficients", dist}}}};
}

class Interchange : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_interchange_" + new_id("t"));
    engine_ = Engine::create_workspace(root_ / "ws", "interchange", model::WorkspaceKind::Project).value();
    for (const auto& [name, role] : std::vector<std::pair<std::string, model::SensorRole>>{
             {"cam0", model::SensorRole::Camera}, {"cam1", model::SensorRole::Camera}, {"cam2", model::SensorRole::Camera},
             {"imu0", model::SensorRole::Imu}, {"lidar0", model::SensorRole::Lidar}}) {
      ids_[name] = engine_->add_sensor(name, role).value().id;
    }
    // A recording with every sensor (content irrelevant: the results below are built by hand).
    const fs::path m = root_ / "rig" / "mav0";
    for (const char* cam : {"cam0", "cam1", "cam2"}) {
      fs::create_directories(m / cam / "data");
      cv::imwrite((m / cam / "data" / "1000000000.png").string(), cv::Mat(8, 8, CV_8U, cv::Scalar(9)));
      write_text(m / cam / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.png\n");
    }
    write_text(m / "imu0" / "data.csv", "#timestamp [ns],wx,wy,wz,ax,ay,az\n1000000000,0,0,0,0,0,9.81\n1005000000,0,0,0,0,0,9.81\n");
    fs::create_directories(m / "lidar0" / "data");
    const float rec[5] = {1.f, 2.f, 3.f, 7.f, 0.f};
    std::ofstream(m / "lidar0" / "data" / "1000000000.xyzit", std::ios::binary).write(reinterpret_cast<const char*>(rec), sizeof(rec));
    write_text(m / "lidar0" / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.xyzit\n");
    DatasetImport imp;
    imp.path = root_ / "rig";
    imp.reader = "euroc_asl";
    for (const char* s : {"cam0", "cam1", "cam2", "imu0", "lidar0"}) imp.bindings[s] = ids_[s];
    dataset_ = engine_->import_dataset(imp).value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(root_);
  }

  // An adopted result built by hand: task, sealed run, passed acceptance validation, adoption.
  model::Run adopt(const std::string& kind, const std::string& algo, const std::vector<std::string>& sensors, const Json& result,
                   const std::vector<model::InputBinding>& inputs = {}) {
    TaskSpec spec;
    spec.kind = kind;
    spec.sensors = sensors;
    spec.dataset_ids = {dataset_};
    if (kind == "camera_intrinsics" || kind == "camera_imu") {
      spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    }
    if (kind == "lidar_camera") spec.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", 0.1}};
    const auto task = engine_->create_task(spec);
    EXPECT_TRUE(task.ok()) << (task.ok() ? "" : task.error().to_string());
    model::Run r;
    r.id = new_id("run");
    r.task_id = task.value().id;
    r.task_revision = 1;
    r.kind = kind;
    r.algorithm_id = algo;
    r.sensors = sensors;
    r.status = RunStatus::Succeeded;
    r.result = result;
    r.inputs = inputs;
    EXPECT_TRUE(engine_->store().begin_run(r).ok());
    r = engine_->store().seal_run(r).value();
    model::Validation v;
    v.run_id = r.id;
    v.task_id = r.task_id;
    v.mode = model::ValidationMode::Acceptance;
    v.acceptance_revision = 1;
    v.compatibility = "compatible";
    v.outcome = model::Outcome::Passed;
    v = engine_->store().add_validation(v).value();
    const auto a = engine_->adopt(v.id, "t");
    EXPECT_TRUE(a.ok()) << (a.ok() ? "" : a.error().to_string());
    return r;
  }
  // Exports the slot and returns the export directory.
  fs::path export_of(const std::string& kind, const std::vector<std::string>& sensors) {
    ExportOptions o;
    o.out_dir = root_ / ("export_" + new_id("x"));
    const auto e = engine_->export_slot(model::slot_key(kind, sensors), o);
    EXPECT_TRUE(e.ok()) << (e.ok() ? "" : e.error().to_string());
    return o.out_dir;
  }
  // Imports a file with the given format and with "auto"; both must read the same format.
  Json import(const fs::path& file, const std::string& format, const std::string& kind, const std::vector<std::string>& sensors,
              const std::string& selector = "") {
    Json values;
    for (const std::string f : {format, std::string("auto")}) {
      ParameterImport pi;
      pi.file = file;
      pi.format = f;
      pi.kind = kind;
      pi.sensors = sensors;
      pi.selector = selector;
      pi.source_type = "prior_system";
      const auto p = engine_->import_parameters(pi);
      EXPECT_TRUE(p.ok()) << file.filename() << " as " << f << ": " << (p.ok() ? "" : p.error().to_string());
      if (!p.ok()) return Json();
      EXPECT_EQ(p.value().source.format, format) << file.filename() << " read as " << f;
      if (values.is_null()) values = p.value().values;
    }
    return values;
  }

  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::map<std::string, std::string> ids_;
  std::string dataset_;
};

TEST_F(Interchange, CameraIntrinsicsAllFormatsRoundTrip) {
  struct Case {
    std::string sensor;
    Json result;
    std::vector<std::pair<std::string, std::string>> files;  // file, format
  };
  const std::vector<Case> cases = {
      {"cam0", camera("pinhole-radtan", {-0.2834567890123, 0.0741234567891, 0.000123456789, -0.000987654321}),
       {{"calibration.json", "mscal_json"}, {"camchain.yaml", "kalibr_camchain"}, {"opencv_camera.yaml", "opencv_yaml"},
        {"camera_info.yaml", "ros_camera_info"}}},
      {"cam1", camera("pinhole-radtan", {-0.29, 0.08, 0.0002, -0.0003, -0.0123456789}),  // k3: not Kalibr
       {{"calibration.json", "mscal_json"}, {"opencv_camera.yaml", "opencv_yaml"}, {"camera_info.yaml", "ros_camera_info"}}},
      {"cam2", camera("pinhole-equi", {0.0101710798924, -0.0108164400299, 0.0059427817694, -0.0016622846678}),
       {{"calibration.json", "mscal_json"}, {"camchain.yaml", "kalibr_camchain"}, {"opencv_camera.yaml", "opencv_yaml"},
        {"camera_info.yaml", "ros_camera_info"}}},
  };
  for (const auto& c : cases) {
    adopt("camera_intrinsics", "camera_intrinsics.opencv", {ids_[c.sensor]}, c.result);
    const auto dir = export_of("camera_intrinsics", {ids_[c.sensor]});
    EXPECT_EQ(fs::exists(dir / "camchain.yaml"), c.sensor != "cam1") << c.sensor;  // k3 has no Kalibr form
    for (const auto& [file, format] : c.files) {
      const auto v = import(dir / file, format, "camera_intrinsics", {c.sensor});
      expect_same_camera(c.result, v, c.sensor + " " + file);
    }
  }
}

TEST_F(Interchange, CameraImuRoundTripKeepsDirectionAndTimeShift) {
  const Json intr = camera("pinhole-radtan", {-0.28, 0.07, 0.0001, -0.0009});
  const auto ir = adopt("camera_intrinsics", "camera_intrinsics.opencv", {ids_["cam0"]}, intr);
  const auto slots = engine_->active_slots();
  model::InputBinding in;
  in.name = "intrinsics";
  in.source = "active";
  in.slot_key = model::slot_key("camera_intrinsics", {ids_["cam0"]});
  in.run_id = ir.id;
  in.validation_id = slots.front().active.validation_id;
  in.values = intr;
  const Json result = {{"T_cam_imu", transform({1.2, -0.4, 2.9}, {0.0471, -0.0479, -0.0697})},
                       {"timeshift_cam_imu_s", -0.00512345678901234}};
  adopt("camera_imu", "camera_imu.accel_lever_arm", {ids_["cam0"], ids_["imu0"]}, result, {in});
  const auto dir = export_of("camera_imu", {ids_["cam0"], ids_["imu0"]});
  for (const auto& [file, format] : std::vector<std::pair<std::string, std::string>>{
           {"calibration.json", "mscal_json"}, {"camchain-imucam.yaml", "kalibr_camchain"}}) {
    const auto v = import(dir / file, format, "camera_imu", {"cam0", "imu0"});
    expect_same_transform(result["T_cam_imu"], v["T_cam_imu"], file);
    // Time offset: same sign convention (t_imu = t_cam + shift), seconds.
    EXPECT_NEAR(v["timeshift_cam_imu_s"].get<double>(), -0.00512345678901234, 1e-15) << file;
  }
  // The camchain-imucam also carries the intrinsics the run used.
  expect_same_camera(intr, import(dir / "camchain-imucam.yaml", "kalibr_camchain", "camera_intrinsics", {"cam0"}, "cam0"),
                     "camchain-imucam intrinsics");
}

TEST_F(Interchange, LidarExtrinsicsRoundTripThroughKittiFiles) {
  const Json lc = {{"T_cam_lidar", transform({1.21, -1.19, 1.22}, {0.06, -0.08, -0.27})}};
  adopt("lidar_camera", "lidar_camera.target_planes", {ids_["cam0"], ids_["lidar0"]}, lc);
  auto dir = export_of("lidar_camera", {ids_["cam0"], ids_["lidar0"]});
  for (const auto& [file, format] : std::vector<std::pair<std::string, std::string>>{
           {"calibration.json", "mscal_json"}, {"calib_velo_to_cam.txt", "kitti_velo_to_cam"}}) {
    expect_same_transform(lc["T_cam_lidar"], import(dir / file, format, "lidar_camera", {"cam0", "lidar0"})["T_cam_lidar"], file);
  }
  const Json li = {{"T_lidar_imu", transform({0.02, -0.03, 1.57}, {-0.808, 0.320, -0.800})}, {"timeshift_lidar_imu_s", 0.0151}};
  adopt("lidar_imu", "lidar_imu.odometry_alignment", {ids_["lidar0"], ids_["imu0"]}, li);
  dir = export_of("lidar_imu", {ids_["lidar0"], ids_["imu0"]});
  for (const auto& [file, format] : std::vector<std::pair<std::string, std::string>>{
           {"calibration.json", "mscal_json"}, {"calib_imu_to_velo.txt", "kitti_imu_to_velo"}}) {
    expect_same_transform(li["T_lidar_imu"], import(dir / file, format, "lidar_imu", {"lidar0", "imu0"})["T_lidar_imu"], file);
  }
  // The time offset only travels in the lossless export (the KITTI file has none).
  EXPECT_NEAR(import(dir / "calibration.json", "mscal_json", "lidar_imu", {"lidar0", "imu0"})["timeshift_lidar_imu_s"].get<double>(),
              0.0151, 1e-15);
}

TEST_F(Interchange, ImuNoiseRoundTripThroughKalibrImuYaml) {
  const Json result = {{"model", "allan_white_rrw_bias"},
                       {"kalibr", {{"accelerometer_noise_density", 1.4123456789e-3}, {"accelerometer_random_walk", 8.6e-5},
                                   {"gyroscope_noise_density", 8.0123456789e-5}, {"gyroscope_random_walk", 2.2e-6}}},
                       {"data", {{"sample_rate_hz", 200.0}}}};
  adopt("imu_noise", "imu_noise.allan", {ids_["imu0"]}, result);
  const auto dir = export_of("imu_noise", {ids_["imu0"]});
  for (const auto& [file, format] : std::vector<std::pair<std::string, std::string>>{
           {"calibration.json", "mscal_json"}, {"imu.yaml", "kalibr_imu"}}) {
    const auto v = import(dir / file, format, "imu_noise", {"imu0"});
    for (auto it = result["kalibr"].begin(); it != result["kalibr"].end(); ++it) {
      EXPECT_NEAR(v["kalibr"][it.key()].get<double>(), it.value().get<double>(), 1e-18) << file << " " << it.key();
    }
    EXPECT_NEAR(v["data"]["sample_rate_hz"].get<double>(), 200.0, 1e-12) << file;
  }
}

TEST_F(Interchange, WrongFilesAreRefused) {
  // A reflection is not a rotation (left-handed frame).
  write_text(root_ / "mirror.txt", "R: 1 0 0 0 1 0 0 0 -1\nT: 0 0 0\n");
  ParameterImport pi;
  pi.file = root_ / "mirror.txt";
  pi.format = "kitti_velo_to_cam";
  pi.kind = "lidar_camera";
  pi.sensors = {"cam0", "lidar0"};
  pi.source_type = "manual";
  auto p = engine_->import_parameters(pi);
  ASSERT_FALSE(p.ok());
  EXPECT_NE(p.error().message.find("reflection"), std::string::npos) << p.error().message;
  // An mscal export of another kind.
  adopt("imu_noise", "imu_noise.allan", {ids_["imu0"]},
        {{"kalibr", {{"accelerometer_noise_density", 1e-3}, {"accelerometer_random_walk", 1e-4}, {"gyroscope_noise_density", 1e-4},
                     {"gyroscope_random_walk", 1e-6}}}});
  pi.file = export_of("imu_noise", {ids_["imu0"]}) / "calibration.json";
  pi.format = "auto";
  p = engine_->import_parameters(pi);
  ASSERT_FALSE(p.ok());
  EXPECT_NE(p.error().message.find("holds a imu_noise result"), std::string::npos) << p.error().message;
  // Unsupported distortion models are named.
  write_text(root_ / "rational.yaml", "image_width: 640\nimage_height: 480\ncamera_name: c\ncamera_matrix:\n  data: [500,0,320,0,500,240,0,0,1]\n"
                                      "distortion_model: rational_polynomial\ndistortion_coefficients:\n  data: [0,0,0,0,0,0,0,0]\n");
  pi.file = root_ / "rational.yaml";
  pi.kind = "camera_intrinsics";
  pi.sensors = {"cam0"};
  p = engine_->import_parameters(pi);
  ASSERT_FALSE(p.ok());
  EXPECT_NE(p.error().message.find("rational_polynomial"), std::string::npos) << p.error().message;
}


// Malformed and ambiguous external files: every one refused with a reason, none read as something else.
TEST_F(Interchange, UnsafeOrAmbiguousExternalFilesAreRefused) {
  const std::string cam = "cam0:\n  camera_model: pinhole\n  intrinsics: [500.0, 500.0, 320.0, 240.0]\n  distortion_model: radtan\n"
                          "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n  resolution: [640, 480]\n";
  auto chain = [&](const std::string& t, const std::string& shift) {
    return cam + "  T_cam_imu:\n  - [1.0, 0.0, 0.0, " + t + "]\n  - [0.0, 1.0, 0.0, 0.0]\n  - [0.0, 0.0, 1.0, 0.0]\n  - [0.0, 0.0, 0.0, 1.0]\n"
                 "  timeshift_cam_imu: " + shift + "\n";
  };
  struct Case {
    std::string name, text, format, kind, expect;
  };
  const std::vector<Case> cases = {
      {"nan_translation.yaml", chain(".nan", "0.0"), "kalibr_camchain", "camera_imu", "not a finite number"},
      {"inf_shift.yaml", chain("0.05", ".inf"), "kalibr_camchain", "camera_imu", "not a finite number"},
      {"millimetres.yaml", chain("50.0", "0.0"), "kalibr_camchain", "camera_imu", "metres"},
      {"milliseconds.yaml", chain("0.05", "15.0"), "kalibr_camchain", "camera_imu", "seconds"},
      {"three_rows.yaml", cam + "  T_cam_imu:\n  - [1, 0, 0, 0]\n  - [0, 1, 0, 0]\n  - [0, 0, 1, 0]\n", "kalibr_camchain", "camera_imu", "T_cam_imu"},
      {"truncated.yaml", cam.substr(0, 60), "kalibr_camchain", "camera_intrinsics", ""},
      {"nan_focal.yaml", "image_width: 640\nimage_height: 480\ncamera_matrix:\n  data: [.nan,0,320,0,500,240,0,0,1]\n"
                         "distortion_coefficients:\n  data: [0,0,0,0,0]\n", "opencv_yaml", "camera_intrinsics", ""},
      {"normalised.yaml", "image_width: 640\nimage_height: 480\ncamera_matrix:\n  data: [0.78,0,0.5,0,1.04,0.5,0,0,1]\n"
                          "distortion_coefficients:\n  data: [0,0,0,0,0]\n", "opencv_yaml", "camera_intrinsics", "normalised"},
      {"other_resolution.yaml", "image_width: 640\nimage_height: 480\ncamera_name: c\ncamera_matrix:\n  data: [1000,0,960,0,1000,600,0,0,1]\n"
                                "distortion_model: plumb_bob\ndistortion_coefficients:\n  data: [0,0,0,0,0]\n", "ros_camera_info", "camera_intrinsics", "outside"},
      {"short_k.txt", "S_00: 1392 512\nK_00: 984.2 0 690 0 980.8\nD_00: 0 0 0 0 0\n", "kitti_cam_to_cam", "camera_intrinsics", "K_00"},
      {"nan_r.txt", "R: nan 0 0 0 1 0 0 0 1\nT: 0 0 0\n", "kitti_velo_to_cam", "lidar_camera", ""},
      {"mirror_mm.txt", "R: 1 0 0 0 1 0 0 0 1\nT: 810 -320 800\n", "kitti_imu_to_velo", "lidar_imu", "metres"},
      {"empty.txt", "", "auto", "camera_intrinsics", "cannot tell the format"},
      {"cut.json", "{\"schema\": \"mscal.calibration_export.v3\", \"kind\": \"camera_intr", "mscal_json", "camera_intrinsics", "not an mscal"},
      {"dso_mixed.txt", "RadTan 0.6 0.9 0.5 240 0 0 0 0\n640 480\ncrop\n640 480\n", "dso_camera", "camera_intrinsics", "neither relative"},
      {"dso_fov.txt", "0.6 0.9 0.5 0.5 0.9\n640 480\ncrop\n640 480\n", "dso_camera", "camera_intrinsics", "FOV"},
      {"dso_kb.txt", "KannalaBrandt 500 500 320 240 0 0 0 0\n640 480\ncrop\n640 480\n", "dso_camera", "camera_intrinsics", "KannalaBrandt"},
      {"binned.yaml", "image_width: 640\nimage_height: 480\ncamera_name: c\nbinning_x: 2\nbinning_y: 2\ncamera_matrix:\n  data: [500,0,320,0,500,240,0,0,1]\n"
                      "distortion_model: plumb_bob\ndistortion_coefficients:\n  data: [0,0,0,0,0]\n", "ros_camera_info", "camera_intrinsics", "binning"},
      {"dso_short.txt", "RadTan 500 500 320 240 0 0\n640 480\n", "dso_camera", "camera_intrinsics", "needs 8"},
  };
  for (const auto& c : cases) {
    write_text(root_ / c.name, c.text);
    ParameterImport pi;
    pi.file = root_ / c.name;
    pi.format = c.format;
    pi.kind = c.kind;
    pi.sensors = c.kind == "camera_intrinsics" ? std::vector<std::string>{"cam0"}
                 : c.kind == "camera_imu"      ? std::vector<std::string>{"cam0", "imu0"}
                 : c.kind == "lidar_camera"    ? std::vector<std::string>{"cam0", "lidar0"}
                                               : std::vector<std::string>{"lidar0", "imu0"};
    pi.source_type = "manual";
    const auto p = engine_->import_parameters(pi);
    ASSERT_FALSE(p.ok()) << c.name << " was imported";
    std::printf("  %-22s refused: %s\n", c.name.c_str(), p.error().message.c_str());
    if (!c.expect.empty()) EXPECT_NE(p.error().message.find(c.expect), std::string::npos) << c.name << ": " << p.error().message;
  }
  EXPECT_TRUE(engine_->parameter_sets().empty());
}

// Static transforms of a bag (scripts/convert/rosbag_params.py): composed through the tree, in the right direction,
// with no time offset claimed. Without a frame for each sensor nothing is guessed.
TEST_F(Interchange, RosStaticTransformsNeedExplicitFrames) {
  // base -> cam: 90 deg about z, then (1, 0, 0); base -> imu: no rotation, (0, 0, 2). p_parent = R p_child + t.
  write_text(root_ / "tf.yaml", "schema: mscal.tf_static/1\ntransforms:\n"
      "  - {parent: base, child: cam, translation: [1, 0, 0], rotation_xyzw: [0, 0, 0.70710678118654757, 0.70710678118654757]}\n"
      "  - {parent: base, child: imu, translation: [0, 0, 2], rotation_xyzw: [0, 0, 0, 1]}\n"
      "  - {parent: elsewhere, child: marker, translation: [0, 0, 0], rotation_xyzw: [0, 0, 0, 1]}\n");
  auto import = [&](const std::string& select, const std::string& kind = "camera_imu") {
    ParameterImport pi;
    pi.file = root_ / "tf.yaml";
    pi.format = "auto";
    pi.kind = kind;
    pi.selector = select;
    pi.sensors = {"cam0", "imu0"};
    pi.source_type = "prior_system";
    return engine_->import_parameters(pi);
  };
  const auto p = import("camera=cam,imu=imu");
  ASSERT_TRUE(p.ok()) << p.error().to_string();
  EXPECT_EQ(p.value().source.format, "ros_tf_static");
  // The IMU's origin (0, 0, 2) in base is (-1, 0, 2) from the camera, turned by -90 deg about z: (0, 1, 2).
  EXPECT_LT(cv::norm(apply(p.value().values["T_cam_imu"], {0, 0, 0}) - cv::Vec3d(0, 1, 2)), 1e-12);
  EXPECT_LT(cv::norm(apply(p.value().values["T_cam_imu"], {1, 0, 0}) - cv::Vec3d(0, 0, 2)), 1e-12);
  EXPECT_FALSE(p.value().values.contains("timeshift_cam_imu_s"));
  for (const auto& [select, expect] : std::vector<std::pair<std::string, std::string>>{
           {"", "select the two sensors"}, {"camera=cam", "select the two sensors"}, {"camera=cam,imu=imu,imu=base", "select the two sensors"},
           {"camera=cam,imu=imu_link", "no frame"}, {"camera=cam,imu=marker", "not connected"}, {"camera=cam,imu=cam", "both sensors"}}) {
    const auto bad = import(select);
    ASSERT_FALSE(bad.ok()) << select;
    EXPECT_NE(bad.error().message.find(expect), std::string::npos) << select << ": " << bad.error().message;
  }
  EXPECT_FALSE(import("camera=cam,imu=imu", "camera_imu_rotation").ok());
}

// DSO camera.txt (the rig carries one, docs/timing.md): absolute and relative forms give the same camera.
TEST_F(Interchange, DsoCameraFilesInAbsoluteAndRelativeForm) {
  const double fx = 458.654, fy = 457.296, cx = 367.215, cy = 248.375, W = 752, H = 480;
  char abs_line[256], rel_line[256];
  std::snprintf(abs_line, sizeof(abs_line), "RadTan %.17g %.17g %.17g %.17g -0.28340811 0.07395907 0.00019359 1.76187114e-05\n", fx, fy, cx, cy);
  std::snprintf(rel_line, sizeof(rel_line), "%.17g %.17g %.17g %.17g -0.28340811 0.07395907 0.00019359 1.76187114e-05\n", fx / W, fy / H,
                (cx + 0.5) / W, (cy + 0.5) / H);
  write_text(root_ / "dso_abs.txt", std::string(abs_line) + "752 480\ncrop\n640 480\n");
  write_text(root_ / "dso_rel.txt", std::string(rel_line) + "752 480\ncrop\n640 480\n");  // unprefixed 8 numbers: RadTan
  write_text(root_ / "dso_equi.txt", "EquiDistant 190.97 190.97 254.93 256.89 0.0034 0.0007 -0.0020 0.0002\n512 512\nnone\n512 512\n");
  write_text(root_ / "dso_pin.txt", "Pinhole 500 500 320 240 0\n640 480\nnone\n640 480\n");
  auto import = [&](const char* file) {
    ParameterImport pi;
    pi.file = root_ / file;
    pi.format = "auto";
    pi.kind = "camera_intrinsics";
    pi.sensors = {"cam0"};
    pi.source_type = "prior_system";
    const auto p = engine_->import_parameters(pi);
    EXPECT_TRUE(p.ok()) << file << ": " << (p.ok() ? "" : p.error().to_string());
    if (p.ok()) EXPECT_EQ(p.value().source.format, "dso_camera") << file;
    return p.ok() ? p.value().values : Json();
  };
  const Json a = import("dso_abs.txt"), r = import("dso_rel.txt");
  ASSERT_TRUE(a.is_object() && r.is_object());
  EXPECT_EQ(a["model"], "pinhole-radtan");
  EXPECT_EQ(a["width"], 752);
  for (const char* k : {"fx", "fy", "cx", "cy"}) EXPECT_NEAR(a["intrinsics"][k].get<double>(), r["intrinsics"][k].get<double>(), 1e-9) << k;
  EXPECT_NEAR(r["intrinsics"]["cx"].get<double>(), cx, 1e-9);  // relative form: cx*W - 0.5 (DSO's convention)
  EXPECT_EQ(a["distortion"]["coefficients"], r["distortion"]["coefficients"]);
  const Json e = import("dso_equi.txt");
  EXPECT_EQ(e["model"], "pinhole-equi");
  EXPECT_EQ(e["distortion"]["coefficients"].size(), 4u);
  const Json p = import("dso_pin.txt");
  EXPECT_EQ(p["distortion"]["coefficients"], Json::array({0.0, 0.0, 0.0, 0.0}));
}

// Reference files written by other tools (not in the repository).
TEST_F(Interchange, ReferenceFilesFromKalibrAndKitti) {
  const char* root = std::getenv("MSCAL_DATASETS");
  if (!root) GTEST_SKIP() << "MSCAL_DATASETS";
  const fs::path tum = fs::path(root) / "tum_vi" / "extracted" / "reference" / "pinhole-equi-1024" / "pinhole-equi-1024";
  const fs::path kitti = fs::path(root) / "kitti_raw" / "extracted" / "2011_09_26";
  if (!fs::exists(tum / "camchain-imucam-imucalib.yaml") || !fs::exists(kitti / "calib_imu_to_velo.txt")) GTEST_SKIP() << "reference files";
  // TUM-VI Kalibr results (reference comparison: the published numbers of these files).
  const auto cam = import(tum / "camchain-imucam-imucalib.yaml", "kalibr_camchain", "camera_intrinsics", {"cam0"}, "cam0");
  EXPECT_EQ(cam["model"], "pinhole-equi");
  EXPECT_NEAR(cam["intrinsics"]["fx"].get<double>(), 380.81042871360756, 1e-9);
  const auto ci = import(tum / "camchain-imucam-imucalib.yaml", "kalibr_camchain", "camera_imu", {"cam0", "imu0"}, "cam0");
  EXPECT_NEAR(ci["T_cam_imu"]["translation"][0].get<double>(), 0.047094247958417004, 1e-15);
  const auto noise = import(tum / "imu-imucalib.yaml", "kalibr_imu", "imu_noise", {"imu0"});
  EXPECT_NEAR(noise["kalibr"]["gyroscope_noise_density"].get<double>(), 0.00016, 1e-18);
  EXPECT_NEAR(noise["data"]["sample_rate_hz"].get<double>(), 200.0, 1e-12);
  // KITTI raw 2011_09_26: IMU (OXTS) -> Velodyne.
  const auto li = import(kitti / "calib_imu_to_velo.txt", "kitti_imu_to_velo", "lidar_imu", {"lidar0", "imu0"});
  EXPECT_NEAR(li["T_lidar_imu"]["translation"][0].get<double>(), -0.8086759, 1e-12);
  EXPECT_NEAR(li["T_lidar_imu"]["rotation"][0][0].get<double>(), 0.9999976, 1e-12);
  const auto lc = import(kitti / "calib_velo_to_cam.txt", "kitti_velo_to_cam", "lidar_camera", {"cam0", "lidar0"});
  EXPECT_TRUE(lc.contains("T_cam_lidar"));
}

}  // namespace
}  // namespace mscal::engine

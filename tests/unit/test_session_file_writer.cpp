// Unit test for GUI session file writer (M5ag).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/session_file_loader.hpp"
#include "workbench/session_file_writer.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

mscal::gui::workbench::GuiSessionDocument make_sample_document() {
  mscal::gui::workbench::GuiSessionDocument doc;
  doc.schema       = mscal::gui::workbench::kGuiSessionSchemaV1;
  doc.session_type = mscal::gui::workbench::kGuiSessionTypeCameraCalibrationReview;
  doc.name         = "unit_test_session";

  mscal::gui::workbench::CameraGuiSession camera;
  camera.artifact_bundle_dir.path = "/tmp/mscal_unit_bundle";
  camera.target_observations.path =
      "/tmp/mscal_unit_bundle/../obs/target_observations.yaml";
  camera.image_dir.path = "/tmp/mscal_unit_images";
  camera.residual_artifact = mscal::gui::workbench::GuiSessionPathRef{
      "/tmp/mscal_unit_residuals.yaml"};
  camera.calibration_report = mscal::gui::workbench::GuiSessionPathRef{
      "/tmp/mscal_unit_report.md"};
  camera.selected_reprojection.view_index  = 2;
  camera.selected_reprojection.frame_path = "frame_b_worst.png";
  camera.selected_reprojection.timestamp_ns = 12345;
  camera.overlay.show_residual_overlay = true;
  camera.overlay.marker_radius         = 4.5f;
  camera.guided = mscal::gui::workbench::GuidedCameraWorkflowState{};
  camera.guided->session_name = "guided round trip";
  camera.guided->raw_dataset_path = "/tmp/raw images";
  camera.guided->camera.image_width = 640;
  camera.guided->camera.image_height = 480;
  // M8e: live-Camera source-type + fake profile are additive session
  // fields; only configuration is persisted, never runtime/thread state.
  camera.guided->data_source_type = "live_camera";
  camera.guided->live_camera_fake_profile = "disconnect";
  // M8f: OpenCV device selector is the same additive-config-only pattern.
  camera.guided->opencv_live_camera_device = "1";
  // M8h: Basler pylon device selector, same additive-config-only pattern.
  camera.guided->basler_live_camera_device = "camemu://0";
  doc.camera = camera;
  mscal::gui::workbench::ImuGuiSession imu;
  imu.guided = mscal::gui::workbench::GuidedImuWorkflowState{};
  imu.guided->session_name = "guided imu round trip";
  imu.guided->raw_csv_path = "/tmp/imu.csv";
  imu.guided->columns.timestamp = "stamp_ns";
  imu.guided->manual_sample_rate = true;
  imu.guided->sample_rate_hz = 200.0;
  // M8e: same additive pattern on the IMU side.
  imu.guided->data_source_type = "live_imu";
  imu.guided->live_imu_fake_profile = "overflow";
  // M8g: serial IMU device selector is the same additive-config-only
  // pattern as opencv_live_camera_device above.
  imu.guided->serial_live_imu_device = "/dev/ttyACM1@57600";
  doc.imu = imu;
  return doc;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_session_file_writer <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::build_camera_gui_session_document;
  using mscal::gui::workbench::gui_session_load_ok;
  using mscal::gui::workbench::kGuiSessionSchemaV1;
  using mscal::gui::workbench::kGuiSessionTypeCameraCalibrationReview;
  using mscal::gui::workbench::load_gui_session_file;
  using mscal::gui::workbench::save_gui_session_file;
  using mscal::gui::workbench::serialize_session_path;

  const std::filesystem::path root = argv[1];
  const auto example_bundle =
      root / "examples/artifacts/camera_calibrate_minimal";

  const auto doc = make_sample_document();
  const auto tmp_base =
      std::filesystem::temp_directory_path() / "mscal_unit_session_writer";
  std::error_code ec;
  std::filesystem::remove_all(tmp_base, ec);
  std::filesystem::create_directories(tmp_base, ec);
  const auto out_file = tmp_base / "saved.mscal-session.yaml";

  auto save = save_gui_session_file(doc, out_file, false);
  if (!save.ok) {
    return fail("save should succeed");
  }
  if (!std::filesystem::is_regular_file(out_file)) {
    return fail("output file missing");
  }

  const auto text = [&]() {
    std::ifstream in(out_file);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
  }();
  if (text.find("schema: mscal.gui_session.v1") == std::string::npos) {
    return fail("schema missing in yaml");
  }
  if (text.find("session_type: camera_calibration_review") == std::string::npos) {
    return fail("session_type missing");
  }
  if (text.find("artifact_bundle_dir:") == std::string::npos) {
    return fail("artifact_bundle_dir missing");
  }
  for (const char* key :
       {"target_observations:", "image_dir:", "residual_artifact:",
        "calibration_report:"}) {
    if (text.find(key) == std::string::npos) {
      return fail(std::string("missing key ") + key);
    }
  }
  if (text.find("selected_reprojection:") == std::string::npos ||
      text.find("frame_b_worst.png") == std::string::npos) {
    return fail("selected_reprojection");
  }
  if (text.find("show_residual_overlay: true") == std::string::npos ||
      text.find("marker_radius:") == std::string::npos) {
    return fail("overlay preferences");
  }
  if (text.find("guided:") == std::string::npos ||
      text.find("configuration_source: generated") == std::string::npos) {
    return fail("guided camera settings");
  }
  if (text.find("guided imu round trip") == std::string::npos ||
      text.find("manual_sample_rate: true") == std::string::npos ||
      text.find("stamp_ns") == std::string::npos) {
    return fail("guided IMU settings");
  }
  if (text.find("live_camera_fake_profile: disconnect") == std::string::npos) {
    return fail("guided camera live-capture fake profile");
  }
  if (text.find("opencv_live_camera_device: 1") == std::string::npos) {
    return fail("guided camera opencv live-capture device");
  }
  if (text.find("basler_live_camera_device: camemu://0") == std::string::npos) {
    return fail("guided camera basler live-capture device");
  }
  if (text.find("data_source_type: live_imu") == std::string::npos ||
      text.find("live_imu_fake_profile: overflow") == std::string::npos) {
    return fail("guided IMU live-capture settings");
  }
  if (text.find("serial_live_imu_device: /dev/ttyACM1@57600") ==
      std::string::npos) {
    return fail("guided IMU serial live-capture device");
  }

  const auto rel_dir  = tmp_base / "rel_parent";
  const auto rel_file = rel_dir / "rel_session.mscal-session.yaml";
  std::filesystem::create_directories(rel_dir, ec);
  const auto rel_serialized =
      serialize_session_path(example_bundle, rel_dir, true);
  if (rel_serialized.find("..") == std::string::npos &&
      rel_serialized.find("examples") == std::string::npos) {
    return fail("relative serialization expected path with examples or ..");
  }

  mscal::gui::workbench::GuiSessionDocument rel_doc = doc;
  rel_doc.camera->artifact_bundle_dir.path = example_bundle.string();
  auto rel_save = save_gui_session_file(rel_doc, rel_file, true);
  if (!rel_save.ok) {
    return fail("relative save should succeed");
  }
  const auto rel_text = [&]() {
    std::ifstream in(rel_file);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
  }();
  const auto bundle_line_start = rel_text.find("artifact_bundle_dir:");
  if (bundle_line_start == std::string::npos) {
    return fail("relative save missing artifact_bundle_dir");
  }

  const auto loaded = load_gui_session_file(out_file);
  if (!gui_session_load_ok(loaded)) {
    return fail("round-trip load failed");
  }
  if (loaded.document.schema != kGuiSessionSchemaV1) {
    return fail("round-trip schema");
  }
  if (loaded.document.session_type != kGuiSessionTypeCameraCalibrationReview) {
    return fail("round-trip session_type");
  }
  if (!loaded.document.camera ||
      loaded.document.camera->artifact_bundle_dir.path.empty()) {
    return fail("round-trip artifact_bundle_dir");
  }
  if (!loaded.resolved_target_observations) {
    return fail("round-trip target_observations");
  }
  if (!loaded.document.camera->guided ||
      loaded.document.camera->guided->session_name != "guided round trip" ||
      loaded.document.camera->guided->camera.image_width != 640) {
    return fail("round-trip guided settings");
  }
  if (loaded.document.camera->guided->data_source_type != "live_camera" ||
      loaded.document.camera->guided->live_camera_fake_profile !=
          "disconnect") {
    return fail("round-trip guided camera live-capture settings");
  }
  if (loaded.document.camera->guided->opencv_live_camera_device != "1") {
    return fail("round-trip guided camera opencv live-capture device");
  }
  if (loaded.document.camera->guided->basler_live_camera_device !=
      "camemu://0") {
    return fail("round-trip guided camera basler live-capture device");
  }
  if (!loaded.document.imu || !loaded.document.imu->guided ||
      loaded.document.imu->guided->session_name != "guided imu round trip" ||
      loaded.document.imu->guided->columns.timestamp != "stamp_ns" ||
      loaded.document.imu->guided->sample_rate_hz != 200.0) {
    return fail("round-trip guided IMU settings");
  }
  if (loaded.document.imu->guided->data_source_type != "live_imu" ||
      loaded.document.imu->guided->live_imu_fake_profile != "overflow") {
    return fail("round-trip guided IMU live-capture settings");
  }
  if (loaded.document.imu->guided->serial_live_imu_device !=
      "/dev/ttyACM1@57600") {
    return fail("round-trip guided IMU serial live-capture device");
  }

  mscal::gui::workbench::GuiSessionDocument imu_doc;
  auto imu_build = mscal::gui::workbench::build_imu_gui_session_document(
      &imu_doc, tmp_base / "imu_bundle", "imu only");
  if (!imu_build.ok) {
    return fail("build IMU session");
  }
  const auto imu_file = tmp_base / "imu.mscal-session.yaml";
  if (!save_gui_session_file(imu_doc, imu_file, false).ok) {
    return fail("save IMU session");
  }
  const auto imu_loaded = load_gui_session_file(imu_file);
  if (!gui_session_load_ok(imu_loaded) || !imu_loaded.document.imu ||
      imu_loaded.document.camera ||
      imu_loaded.document.session_type !=
          mscal::gui::workbench::kGuiSessionTypeImuAllanReview) {
    return fail("round-trip IMU-only session");
  }

  mscal::gui::workbench::GuiSessionDocument bad_doc = doc;
  bad_doc.schema = "wrong.v0";
  if (save_gui_session_file(bad_doc, out_file, false).ok) {
    return fail("wrong schema should not save");
  }

  mscal::gui::workbench::GuiSessionDocument no_bundle;
  no_bundle.schema       = kGuiSessionSchemaV1;
  no_bundle.session_type = kGuiSessionTypeCameraCalibrationReview;
  no_bundle.camera = mscal::gui::workbench::CameraGuiSession{};
  no_bundle.camera->artifact_bundle_dir.path = "";
  if (save_gui_session_file(no_bundle, out_file, false).ok) {
    return fail("empty artifact_bundle_dir should not save");
  }

  auto build_fail = build_camera_gui_session_document(nullptr, example_bundle,
                                                     "x", nullptr);
  if (build_fail.ok) {
    return fail("null output should fail build");
  }
  auto build_empty = build_camera_gui_session_document(
      &no_bundle, std::filesystem::path{}, "x", nullptr);
  if (build_empty.ok) {
    return fail("empty bundle dir should fail build");
  }

  const auto bad_out = tmp_base / "no_such_parent_dir_xyz" / "deep" / "s.yaml";
  if (save_gui_session_file(doc, bad_out, false).ok) {
    // create_directories should succeed; file write should work
  }

  std::filesystem::remove_all(tmp_base, ec);
  std::cout << "[pass] unit_session_file_writer\n";
  return 0;
}

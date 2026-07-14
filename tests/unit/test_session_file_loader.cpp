// Unit test for GUI session file loader (M5af).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/session_file_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_session_file_loader <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::gui_session_load_ok;
  using mscal::gui::workbench::kGuiSessionSchemaV1;
  using mscal::gui::workbench::kGuiSessionTypeCameraCalibrationReview;
  using mscal::gui::workbench::load_gui_session_file;

  const std::filesystem::path root = argv[1];
  const auto example =
      root / "examples/sessions/camera_review_minimal.mscal-session.yaml";

  const auto loaded = load_gui_session_file(example);
  if (!gui_session_load_ok(loaded)) {
    return fail("example session should parse");
  }
  if (loaded.document.schema != kGuiSessionSchemaV1) {
    return fail("schema mismatch");
  }
  if (loaded.document.session_type != kGuiSessionTypeCameraCalibrationReview) {
    return fail("session_type mismatch");
  }
  if (!loaded.document.camera) {
    return fail("camera block missing");
  }
  if (loaded.document.camera->guided) {
    return fail("legacy example should load without a guided block");
  }
  if (loaded.document.imu) {
    return fail("legacy example should load without an IMU block");
  }
  if (loaded.document.camera->artifact_bundle_dir.path.empty()) {
    return fail("artifact_bundle_dir original path empty");
  }
  if (loaded.resolved_artifact_bundle_dir.empty()) {
    return fail("resolved artifact_bundle_dir empty");
  }
  if (!std::filesystem::is_directory(loaded.resolved_artifact_bundle_dir)) {
    return fail("resolved artifact_bundle_dir should exist for example");
  }
  if (!loaded.resolved_target_observations ||
      !std::filesystem::is_regular_file(*loaded.resolved_target_observations)) {
    return fail("resolved target_observations");
  }
  if (!loaded.resolved_image_dir ||
      !std::filesystem::is_directory(*loaded.resolved_image_dir)) {
    return fail("resolved image_dir");
  }
  if (!loaded.resolved_residual_artifact ||
      !std::filesystem::is_regular_file(*loaded.resolved_residual_artifact)) {
    return fail("resolved residual_artifact");
  }
  if (!loaded.resolved_calibration_report ||
      !std::filesystem::is_regular_file(*loaded.resolved_calibration_report)) {
    return fail("resolved calibration_report");
  }
  if (!loaded.document.camera->selected_reprojection.frame_path.empty()) {
    if (loaded.document.camera->selected_reprojection.frame_path.find(
            "frame_b") == std::string::npos) {
      return fail("selected_reprojection frame_path");
    }
  } else {
    return fail("selected_reprojection frame_path empty");
  }
  if (!loaded.overlay_block_present) {
    return fail("overlay block should be present");
  }
  if (!loaded.overlay.show_residual_overlay) {
    return fail("overlay show_residual_overlay");
  }

  const auto tmp_base =
      std::filesystem::temp_directory_path() / "mscal_unit_session_loader";
  std::error_code ec;
  std::filesystem::remove_all(tmp_base, ec);
  std::filesystem::create_directories(tmp_base, ec);

  const auto rel_session = tmp_base / "rel_session.mscal-session.yaml";
  {
    std::ofstream out(rel_session);
    out << "schema: mscal.gui_session.v1\n"
           "session_type: camera_calibration_review\n"
           "camera:\n"
           "  artifact_bundle_dir: sub/bundle\n";
    std::filesystem::create_directories(tmp_base / "sub/bundle", ec);
  }
  const auto rel_loaded = load_gui_session_file(rel_session);
  if (!gui_session_load_ok(rel_loaded)) {
    return fail("relative session should parse");
  }
  if (rel_loaded.resolved_artifact_bundle_dir.filename() != "bundle") {
    return fail("relative path resolution");
  }

  const auto bad_schema = tmp_base / "bad_schema.yaml";
  {
    std::ofstream out(bad_schema);
    out << "schema: wrong.v0\nsession_type: camera_calibration_review\n";
  }
  if (gui_session_load_ok(load_gui_session_file(bad_schema))) {
    return fail("wrong schema should fail");
  }

  const auto bad_type = tmp_base / "bad_type.yaml";
  {
    std::ofstream out(bad_type);
    out << "schema: mscal.gui_session.v1\nsession_type: unknown_review\n";
  }
  const auto type_loaded = load_gui_session_file(bad_type);
  if (gui_session_load_ok(type_loaded)) {
    return fail("unsupported session_type should fail");
  }
  if (type_loaded.errors.empty() ||
      type_loaded.errors.front().find("unsupported session_type") ==
          std::string::npos) {
    return fail("unsupported session_type message");
  }

  const auto no_bundle = tmp_base / "no_bundle.yaml";
  {
    std::ofstream out(no_bundle);
    out << "schema: mscal.gui_session.v1\n"
           "session_type: camera_calibration_review\n"
           "camera:\n"
           "  target_observations: missing.yaml\n";
  }
  const auto nb_loaded = load_gui_session_file(no_bundle);
  if (gui_session_load_ok(nb_loaded)) {
    return fail("missing artifact_bundle_dir should fail");
  }

  const auto warn_session = tmp_base / "warn_paths.yaml";
  {
    std::ofstream out(warn_session);
    out << "schema: mscal.gui_session.v1\n"
           "session_type: camera_calibration_review\n"
           "camera:\n"
           "  artifact_bundle_dir: sub/bundle\n"
           "  target_observations: no_such_obs.yaml\n";
  }
  const auto warn_loaded = load_gui_session_file(warn_session);
  if (!gui_session_load_ok(warn_loaded)) {
    return fail("session with missing optional path should still parse");
  }
  bool warned = false;
  for (const auto& w : warn_loaded.warnings) {
    if (w.find("target_observations") != std::string::npos) {
      warned = true;
    }
  }
  if (!warned) {
    return fail("expected warning for missing target_observations");
  }

  std::filesystem::remove_all(tmp_base, ec);
  std::cout << "[pass] unit_session_file_loader\n";
  return 0;
}

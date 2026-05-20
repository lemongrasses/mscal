// mscal-cli — Wave 0a skeleton.
//
// At Wave 0a, the CLI parses arguments for the three Phase 1 subcommands but
// every body returns ExitCode::Internal (5) with a not-implemented message.
// Real subcommand bodies arrive in:
//   - imu-calibrate    : M2
//   - camera-calibrate : M4 / M5b / M6
//   - inspect-dataset  : M7
//
// Exit code conventions (kept stable from Wave 0a onward):
//   0  ok
//   1  user error          (bad args, bad YAML)
//   2  dataset error       (missing files, bad timestamps)
//   3  quality-gate failure
//   4  backend unavailable (e.g. aprilgrid_detector_unavailable)
//   5  internal / not implemented

#include <iostream>
#include <string>

#include <CLI/CLI.hpp>
#include <mscal/capabilities.hpp>

namespace {

enum class ExitCode : int {
  Ok                  = 0,
  UserError           = 1,
  DatasetError        = 2,
  QualityGateFailure  = 3,
  BackendUnavailable  = 4,
  Internal            = 5,
};

int not_implemented(const char* subcommand) {
  std::cerr << "mscal-cli " << subcommand
            << ": not implemented yet (Wave 0a scaffold).\n";
  return static_cast<int>(ExitCode::Internal);
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App app{"mscal-cli — Multi-Sensor Calibration Workbench CLI"};
  app.set_version_flag("--version", std::string{MSCAL_VERSION_STRING});
  app.require_subcommand(1);

  std::string log_level = "info";
  std::string out_dir;
  app.add_option("--log-level", log_level,
                 "Log level (trace|debug|info|warn|error)")
      ->capture_default_str();
  app.add_option("--out", out_dir, "Output directory");

  // -- inspect-dataset -------------------------------------------------------
  auto* inspect = app.add_subcommand(
      "inspect-dataset",
      "Inspect IMU CSV / image dir / target config and write diagnostics.yaml.");
  std::string inspect_imu;
  std::string inspect_images;
  std::string inspect_target;
  inspect->add_option("--imu", inspect_imu, "Path to IMU CSV");
  inspect->add_option("--images", inspect_images, "Path to image directory");
  inspect->add_option("--target", inspect_target, "Path to target config YAML");
  inspect->callback([&]() {
    std::exit(not_implemented("inspect-dataset"));
  });

  // -- imu-calibrate ---------------------------------------------------------
  auto* imu = app.add_subcommand(
      "imu-calibrate",
      "Compute Allan deviation and fit noise model from an IMU CSV.");
  std::string imu_input;
  std::string imu_sensor_id = "imu0";
  double imu_min_tau = 0.01;
  double imu_max_tau = 1000.0;
  std::string imu_quality_profile = "relaxed_sample_validation";
  imu->add_option("--input", imu_input, "Path to IMU CSV")->required();
  imu->add_option("--sensor-id", imu_sensor_id, "Sensor identifier")
      ->capture_default_str();
  imu->add_option("--allan-min-tau", imu_min_tau, "Minimum Allan tau (s)")
      ->capture_default_str();
  imu->add_option("--allan-max-tau", imu_max_tau, "Maximum Allan tau (s)")
      ->capture_default_str();
  imu->add_option("--quality-profile", imu_quality_profile, "Quality gate profile")
      ->capture_default_str();
  imu->callback([&]() { std::exit(not_implemented("imu-calibrate")); });

  // -- camera-calibrate ------------------------------------------------------
  auto* camera = app.add_subcommand(
      "camera-calibrate",
      "Run target detection + intrinsics on an image dataset.");
  std::string cam_request;
  std::string cam_images;
  std::string cam_target;
  std::string cam_model = "pinhole_radtan";
  std::string cam_camera_id = "cam0";
  camera->add_option("--request", cam_request,
                     "Path to mscal.calibration_request.v1.yaml (preferred)");
  camera->add_option("--images", cam_images, "Path to image directory");
  camera->add_option("--target", cam_target, "Path to target config YAML");
  camera->add_option("--model", cam_model,
                     "Camera model (pinhole_radtan|pinhole_equidistant)")
      ->capture_default_str();
  camera->add_option("--camera-id", cam_camera_id, "Camera identifier")
      ->capture_default_str();
  camera->callback([&]() { std::exit(not_implemented("camera-calibrate")); });

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError& e) {
    return app.exit(e);
  }

  return static_cast<int>(ExitCode::Ok);
}

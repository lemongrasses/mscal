// mscal-cli — top-level entry point.
//
// Wave 0a wired three CLI11 subcommands as "not implemented" callbacks.
// M1 lit up `inspect-dataset --imu` end to end using the IMU CSV
// adapter. M1b (this commit) refactors that path to go through the
// format-neutral adapter registry: CSV is now the first concrete
// adapter, not the underlying dataset model, and `--imu-format
// auto|csv` is supported. Future adapters (rosbag1, rosbag2, binary
// packet logs, vendor-specific IMU logs) plug in by registering a new
// reader; the CLI does not need to know about each format individually.
//
// Exit code conventions (kept stable from Wave 0a onward):
//   0  ok
//   1  user error          (bad args, bad YAML)
//   2  dataset error       (missing files, bad timestamps)
//   3  quality-gate failure
//   4  backend unavailable (e.g. aprilgrid_detector_unavailable)
//   5  internal / not implemented

#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>

#include <CLI/CLI.hpp>

#include <mscal/adapters/common/imu_adapter_registry.hpp>
#include <mscal/adapters/common/imu_data_source_config.hpp>
#include <mscal/adapters/common/imu_dataset.hpp>
#include <mscal/adapters/common/imu_dataset_reader.hpp>
#include <mscal/adapters/common/imu_diagnostics_builder.hpp>
#include <mscal/adapters/imu_csv/imu_csv_reader.hpp>
#include <mscal/capabilities.hpp>
#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>
#include <mscal/reports/diagnostics.hpp>
#include <mscal/sensors/sensor_id.hpp>
#include <mscal/time/time_unit.hpp>

namespace {

enum class ExitCode : int {
  Ok                  = 0,
  UserError           = 1,
  DatasetError        = 2,
  QualityGateFailure  = 3,
  BackendUnavailable  = 4,
  Internal            = 5,
};

ExitCode exit_code_for(mscal::ErrorCode c) {
  using mscal::ErrorCode;
  switch (c) {
    case ErrorCode::Ok:                          return ExitCode::Ok;
    case ErrorCode::UserError:
    case ErrorCode::InvalidArgument:             return ExitCode::UserError;
    case ErrorCode::IoError:
    case ErrorCode::DatasetError:
    case ErrorCode::ImuCsvHeaderInvalid:
    case ErrorCode::ImuCsvRowInvalid:
    case ErrorCode::ImuTimestampNonMonotonic:
    case ErrorCode::ImuSampleRateUnstable:       return ExitCode::DatasetError;
    case ErrorCode::QualityGateFailure:          return ExitCode::QualityGateFailure;
    case ErrorCode::BackendUnavailable:
    case ErrorCode::CapabilityMissing:
    case ErrorCode::TargetDetectorUnavailable:
    case ErrorCode::AprilgridDetectorUnavailable: return ExitCode::BackendUnavailable;
    default:                                     return ExitCode::Internal;
  }
}

int not_implemented(const char* subcommand) {
  std::cerr << "mscal-cli " << subcommand
            << ": not implemented yet.\n";
  return static_cast<int>(ExitCode::Internal);
}

// Build the registry with the adapters this binary knows about. Today
// only the CSV adapter is registered; future adapters land here as new
// libraries appear in adapters/. The wiring is intentionally explicit
// so the supported-format list in this file is the source of truth.
mscal::adapters::common::ImuAdapterRegistry make_default_imu_registry() {
  mscal::adapters::common::ImuAdapterRegistry registry;
  mscal::adapters::imu_csv::register_imu_csv_adapter(registry);
  return registry;
}

// inspect-dataset --imu: load via adapter registry, write
// diagnostics.yaml + artifacts.yaml, print a one-screen summary.
int run_inspect_dataset_imu(const std::string& imu_path,
                            const std::string& imu_format,
                            const std::string& sensor_id_str,
                            const std::string& out_dir) {
  namespace fs     = std::filesystem;
  namespace common = mscal::adapters::common;

  if (imu_path.empty()) {
    std::cerr << "inspect-dataset: --imu is required "
                 "(other inputs land in later milestones).\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "inspect-dataset: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (!fs::exists(imu_path)) {
    std::cerr << "inspect-dataset: IMU input not found: "
              << imu_path << "\n";
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "inspect-dataset: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto registry = make_default_imu_registry();

  common::ImuDataSourceConfig config;
  config.input_path        = imu_path;
  config.sensor_id         = sensor_id_str;
  config.requested_format  = imu_format.empty() ? std::string{"auto"}
                                                : imu_format;

  auto loaded = common::load_imu_dataset(registry, config);
  if (!loaded.ok()) {
    std::cerr << "inspect-dataset: " << loaded.error().message() << "\n";
    return static_cast<int>(exit_code_for(loaded.code()));
  }

  const auto& load = loaded.value();
  auto imu_diag = common::build_imu_diagnostics(load.dataset, load.metadata);

  // Wrap the per-sensor diagnostics in a Diagnostics envelope and write it.
  mscal::Diagnostics doc;
  doc.run_id     = "";
  doc.has_imu    = true;
  doc.imu        = imu_diag;
  doc.has_camera = false;

  const auto diag_path = (fs::path{out_dir} / "diagnostics.yaml").string();
  if (auto s = mscal::io::save_diagnostics_to_file(doc, diag_path); !s.ok()) {
    std::cerr << "inspect-dataset: failed to write " << diag_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  // Build the artifact manifest.
  mscal::ArtifactIndex artifacts;
  artifacts.run_id           = doc.run_id;
  artifacts.out_dir          = out_dir;
  artifacts.named["diagnostics"] = "diagnostics.yaml";

  const auto artifacts_path = (fs::path{out_dir} / "artifacts.yaml").string();
  if (auto s = mscal::io::save_artifact_index_to_file(artifacts, artifacts_path);
      !s.ok()) {
    std::cerr << "inspect-dataset: failed to write " << artifacts_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  // Concise human-readable summary on stdout.
  const auto& d = imu_diag;
  std::cout
      << "inspect-dataset (imu)\n"
      << "  adapter             : " << load.metadata.adapter_name << "\n"
      << "  detected_format     : " << load.metadata.detected_format << "\n"
      << "  input               : " << d.input_path << "\n"
      << "  sensor              : " << d.sensor_id.to_string() << "\n"
      << "  sample_count        : " << d.sample_count << "\n"
      << "  duration_s          : " << d.duration_s << "\n"
      << "  sample_rate_hz      : " << d.sample_rate_hz << "\n"
      << "  median_dt_s         : " << d.median_dt_s << "\n"
      << "  inferred_time_unit  : " << mscal::time_unit_name(d.inferred_time_unit) << "\n"
      << "  timestamp_monotonic : " << (d.timestamp_monotonic ? "yes" : "no") << "\n"
      << "  duplicate_count     : " << d.duplicate_timestamp_count << "\n"
      << "  non_monotonic_count : " << d.non_monotonic_count << "\n"
      << "  gap_count           : " << d.gap_count << "\n"
      << "  warnings_count      : " << d.warnings.size() << "\n"
      << "  out_dir             : " << out_dir << "\n";

  return static_cast<int>(ExitCode::Ok);
}

}  // namespace

int main(int argc, char** argv) {
  CLI::App app{"mscal-cli — Multi-Sensor Calibration Workbench CLI"};
  app.set_version_flag("--version", std::string{MSCAL_VERSION_STRING});
  app.require_subcommand(1);

  std::string log_level = "info";
  app.add_option("--log-level", log_level,
                 "Log level (trace|debug|info|warn|error)")
      ->capture_default_str();

  // -- inspect-dataset -------------------------------------------------------
  auto* inspect = app.add_subcommand(
      "inspect-dataset",
      "Inspect an IMU dataset (M1) / image dir (later) and write diagnostics.yaml.");
  std::string inspect_imu;
  std::string inspect_imu_format = "auto";
  std::string inspect_images;
  std::string inspect_target;
  std::string inspect_sensor_id = "imu0";
  std::string inspect_out;
  inspect->add_option("--imu",        inspect_imu,
                      "Path to IMU dataset (CSV today; more formats land "
                      "as new adapters)");
  inspect->add_option("--imu-format", inspect_imu_format,
                      "IMU adapter to use (auto|csv). Default: auto.")
      ->capture_default_str();
  inspect->add_option("--images",     inspect_images,
                      "Path to image directory (later milestone)");
  inspect->add_option("--target",     inspect_target,
                      "Path to target config YAML (later milestone)");
  inspect->add_option("--sensor-id",  inspect_sensor_id,
                      "Sensor id for the IMU input")
      ->capture_default_str();
  inspect->add_option("--out",        inspect_out, "Output directory");
  inspect->callback([&]() {
    if (!inspect_images.empty() || !inspect_target.empty()) {
      std::cerr << "inspect-dataset: --images / --target paths arrive in a later milestone.\n";
      std::exit(static_cast<int>(ExitCode::Internal));
    }
    std::exit(run_inspect_dataset_imu(inspect_imu, inspect_imu_format,
                                      inspect_sensor_id, inspect_out));
  });

  // -- imu-calibrate (not implemented until M2) ------------------------------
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

  // -- camera-calibrate (not implemented yet) --------------------------------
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

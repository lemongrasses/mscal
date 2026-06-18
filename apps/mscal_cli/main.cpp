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

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <CLI/CLI.hpp>

#include <mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp>
#include <mscal/adapters/euroc_camera/euroc_camera_reader.hpp>
#include <mscal/adapters/common/camera_adapter_registry.hpp>
#include <mscal/adapters/common/camera_data_source_config.hpp>
#include <mscal/adapters/common/camera_dataset_reader.hpp>
#include <mscal/adapters/common/camera_diagnostics_builder.hpp>
#include <mscal/adapters/common/camera_diagnostics_yaml.hpp>
#include <mscal/adapters/common/imu_adapter_registry.hpp>
#include <mscal/adapters/common/imu_data_source_config.hpp>
#include <mscal/adapters/common/imu_dataset.hpp>
#include <mscal/adapters/common/imu_dataset_reader.hpp>
#include <mscal/adapters/common/imu_diagnostics_builder.hpp>
#include <mscal/adapters/euroc_imu/euroc_imu_reader.hpp>
#include <mscal/adapters/imu_csv/imu_csv_reader.hpp>
#include <mscal/backend/allan_variance/allan_options.hpp>
#include <mscal/backend/allan_variance/allan_result.hpp>
#include <mscal/backend/allan_variance/imu_allan.hpp>
#include <mscal/calibration/imu_calibration/imu_calibration_options.hpp>
#include <mscal/calibration/imu_calibration/imu_calibration_runner.hpp>
#include <mscal/capabilities.hpp>
#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>
#include <mscal/reports/diagnostics.hpp>
#include <mscal/reports/quality_report.hpp>
#include <mscal/sensors/sensor_id.hpp>
#include <mscal/time/time_unit.hpp>
#include <mscal/backend/target_detection/target_config_yaml.hpp>
#include <mscal/targets/target_config.hpp>
#include <mscal/targets/target_type.hpp>

#include "camera_calibrate.hpp"
#include "detect_targets_debug.hpp"
#include "select_target_observations.hpp"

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
    case ErrorCode::ImuSampleRateUnstable:
    case ErrorCode::ParseError:                  return ExitCode::DatasetError;
    case ErrorCode::QualityGateFailure:          return ExitCode::QualityGateFailure;
    case ErrorCode::BackendUnavailable:
    case ErrorCode::CapabilityMissing:
    case ErrorCode::TargetDetectorUnavailable:
    case ErrorCode::AprilgridDetectorUnavailable: return ExitCode::BackendUnavailable;
    default:                                     return ExitCode::Internal;
  }
}

// Build the registry with the adapters this binary knows about. Today
// only the CSV adapter is registered; future adapters land here as new
// libraries appear in adapters/. The wiring is intentionally explicit
// so the supported-format list in this file is the source of truth.
mscal::adapters::common::ImuAdapterRegistry make_default_imu_registry() {
  mscal::adapters::common::ImuAdapterRegistry registry;
  mscal::adapters::euroc_imu::register_euroc_imu_adapter(registry);
  mscal::adapters::imu_csv::register_imu_csv_adapter(registry);
  return registry;
}

mscal::adapters::common::CameraAdapterRegistry make_default_camera_registry() {
  mscal::adapters::common::CameraAdapterRegistry registry;
  mscal::adapters::euroc_camera::register_euroc_camera_adapter(registry);
  mscal::adapters::camera_image_folder::register_camera_image_folder_adapter(
      registry);
  return registry;
}

// Map CLI --timestamp-source / --timestamp-file to adapter config.
// When --timestamp-file is set without --timestamp-source, infer sidecar_csv.
bool apply_camera_timestamp_options(
    const std::string& timestamp_source_cli,
    const std::string& timestamp_file_cli,
    mscal::adapters::common::CameraDataSourceConfig& config,
    std::string& err) {
  namespace common = mscal::adapters::common;
  const bool has_source = !timestamp_source_cli.empty();
  const bool has_file   = !timestamp_file_cli.empty();

  if (has_source) {
    const std::string src = timestamp_source_cli;
    if (src != "none" && src != "sidecar_csv") {
      err = "inspect-dataset: unsupported --timestamp-source '" + src +
            "'. Supported: none, sidecar_csv.";
      return false;
    }
    if (src == "none") {
      if (has_file) {
        err = "inspect-dataset: --timestamp-file cannot be used with "
              "--timestamp-source none.";
        return false;
      }
      config.timestamp_source = std::nullopt;
      config.timestamp_file   = std::nullopt;
      return true;
    }
    config.timestamp_source = std::string{"sidecar_csv"};
    if (!has_file) {
      err = "inspect-dataset: --timestamp-source sidecar_csv requires "
            "--timestamp-file.";
      return false;
    }
    config.timestamp_file = timestamp_file_cli;
    return true;
  }

  if (has_file) {
    config.timestamp_source = std::string{"sidecar_csv"};
    config.timestamp_file   = timestamp_file_cli;
    return true;
  }

  config.timestamp_source = std::nullopt;
  config.timestamp_file   = std::nullopt;
  return true;
}

bool validate_camera_image_format(
    const std::string& image_format,
    const mscal::adapters::common::CameraAdapterRegistry& registry,
    std::string& err) {
  const std::string fmt =
      image_format.empty() ? std::string{"auto"} : image_format;
  if (fmt == "auto") return true;
  if (registry.has_adapter(fmt)) return true;
  err = "inspect-dataset: unsupported --image-format '" + image_format +
        "'. Supported formats: " +
        [&registry]() {
          std::string out;
          for (const auto& f : registry.supported_formats()) {
            if (!out.empty()) out += ", ";
            out += f;
          }
          return out;
        }() +
        ".";
  return false;
}

// inspect-dataset --images: load via camera adapter registry, write
// diagnostics.yaml + artifacts.yaml, print a one-screen summary.
int run_inspect_dataset_images(
    const std::string& images_path,
    const std::string& image_format,
    const std::string& timestamp_source,
    const std::string& timestamp_file,
    const std::string& sensor_id_str,
    const std::string& out_dir) {
  namespace fs     = std::filesystem;
  namespace common = mscal::adapters::common;

  if (images_path.empty()) {
    std::cerr << "inspect-dataset: --images is required for image inspection.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "inspect-dataset: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "inspect-dataset: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto registry = make_default_camera_registry();
  std::string err;
  if (!validate_camera_image_format(image_format, registry, err)) {
    std::cerr << err << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  common::CameraDataSourceConfig config;
  config.input_path       = images_path;
  config.sensor_id        = sensor_id_str;
  config.requested_format = image_format.empty() ? std::string{"auto"}
                                                 : image_format;
  if (!apply_camera_timestamp_options(timestamp_source, timestamp_file, config,
                                      err)) {
    std::cerr << err << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto loaded = common::load_camera_dataset(registry, config);
  if (!loaded.ok()) {
    std::cerr << "inspect-dataset: " << loaded.error().message() << "\n";
    return static_cast<int>(exit_code_for(loaded.error().code()));
  }

  const auto& load = loaded.value();
  auto cam_diag =
      common::build_camera_diagnostics(load, load.metadata);

  const auto diag_path = (fs::path{out_dir} / "diagnostics.yaml").string();
  if (auto s = common::save_camera_inspect_diagnostics_to_file(cam_diag,
                                                               diag_path);
      !s.ok()) {
    std::cerr << "inspect-dataset: failed to write " << diag_path << ": "
              << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  mscal::ArtifactIndex artifacts;
  artifacts.run_id               = "";
  artifacts.out_dir              = out_dir;
  artifacts.named["diagnostics"] = "diagnostics.yaml";

  const auto artifacts_path = (fs::path{out_dir} / "artifacts.yaml").string();
  if (auto s = mscal::io::save_artifact_index_to_file(artifacts, artifacts_path);
      !s.ok()) {
    std::cerr << "inspect-dataset: failed to write " << artifacts_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  const auto& d = cam_diag;
  std::cout << "inspect-dataset (images)\n"
            << "  input               : " << d.input_path << "\n"
            << "  sensor              : " << d.sensor_id.to_string() << "\n"
            << "  format              : " << d.detected_format << "\n"
            << "  frame_count         : " << d.frame_count << "\n"
            << "  timestamps_provided : "
            << (d.timestamps_provided ? "yes" : "no") << "\n";
  if (d.timestamps_provided) {
    std::cout << "  duration_s          : " << d.duration_s << "\n"
              << "  sample_rate_hz      : " << d.sample_rate_hz << "\n";
  } else {
    std::cout << "  duration_s          : 0\n"
              << "  sample_rate_hz      : 0\n";
  }
  std::cout << "  gap_count           : " << d.gap_count << "\n"
            << "  warnings_count      : " << d.warnings.size() << "\n"
            << "  out_dir             : " << out_dir << "\n";

  return static_cast<int>(ExitCode::Ok);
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

// imu-allan-debug: run MATLAB-compatible Allan-variance analysis on an
// IMU dataset and dump per-axis curves + noise summary. This is the M2a
// debug surface that lets users (and the parity test harness) drive the
// new backend without having to wait for the full imu-calibrate
// pipeline in M2b.
int run_imu_allan_debug(const std::string& imu_path,
                        const std::string& imu_format,
                        const std::string& sensor_id_str,
                        const std::string& out_dir) {
  namespace fs     = std::filesystem;
  namespace common = mscal::adapters::common;
  namespace av     = mscal::backend::allan_variance;

  if (imu_path.empty()) {
    std::cerr << "imu-allan-debug: --imu is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "imu-allan-debug: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (!fs::exists(imu_path)) {
    std::cerr << "imu-allan-debug: IMU input not found: " << imu_path << "\n";
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "imu-allan-debug: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto registry = make_default_imu_registry();
  common::ImuDataSourceConfig src;
  src.input_path       = imu_path;
  src.sensor_id        = sensor_id_str;
  src.requested_format = imu_format.empty() ? std::string{"auto"} : imu_format;
  auto loaded = common::load_imu_dataset(registry, src);
  if (!loaded.ok()) {
    std::cerr << "imu-allan-debug: " << loaded.error().message() << "\n";
    return static_cast<int>(exit_code_for(loaded.code()));
  }
  const auto& dataset = loaded.value().dataset;

  av::AllanOptions opt;
  auto allan = av::compute_imu_allan_matlab_compatible(dataset, opt);
  if (!allan.ok()) {
    std::cerr << "imu-allan-debug: " << allan.error().message() << "\n";
    return static_cast<int>(exit_code_for(allan.code()));
  }
  const auto& a = allan.value();

  // --- allan_curve.csv -------------------------------------------------------
  const auto curve_path = (fs::path{out_dir} / "allan_curve.csv").string();
  {
    std::ofstream f{curve_path};
    if (!f) {
      std::cerr << "imu-allan-debug: cannot write " << curve_path << "\n";
      return static_cast<int>(ExitCode::DatasetError);
    }
    f << "tau_s,cluster_size_m,effective_sample_count,"
         "gyro_x_adev_rad_per_s,gyro_y_adev_rad_per_s,gyro_z_adev_rad_per_s,"
         "accel_x_adev_m_per_s2,accel_y_adev_m_per_s2,accel_z_adev_m_per_s2\n";
    f << std::setprecision(17);
    const std::size_t L = a.gyro_x.tau_s.size();
    for (std::size_t i = 0; i < L; ++i) {
      f << a.gyro_x.tau_s[i] << ","
        << a.gyro_x.cluster_size_m[i] << ","
        << a.gyro_x.effective_sample_count[i] << ","
        << a.gyro_x.adev[i] << ","
        << a.gyro_y.adev[i] << ","
        << a.gyro_z.adev[i] << ","
        << a.accel_x.adev[i] << ","
        << a.accel_y.adev[i] << ","
        << a.accel_z.adev[i] << "\n";
    }
  }

  // --- allan_noise_summary.yaml ---------------------------------------------
  const auto sum_path =
      (fs::path{out_dir} / "allan_noise_summary.yaml").string();
  {
    std::ofstream f{sum_path};
    if (!f) {
      std::cerr << "imu-allan-debug: cannot write " << sum_path << "\n";
      return static_cast<int>(ExitCode::DatasetError);
    }
    f << std::setprecision(17);
    f << "schema: mscal.imu_allan_noise.v1\n";
    f << "sensor_id: " << dataset.sensor_id.id() << "\n";
    f << "sample_count: " << a.sample_count << "\n";
    f << "sample_interval_s: " << a.sample_interval_s << "\n";
    f << "sample_rate_hz: " << a.sample_rate_hz << "\n";
    f << "matlab_compatible_overlapping: true\n";
    auto emit = [&](const char* family, const char* axis,
                    const av::AllanAxisNoise& n,
                    bool is_gyro_family) {
      // Conversions match ErrorModel.m table column conventions
      // (see docs/imu_allan_algorithm.md §unit-conventions).
      const double rad2deg = 180.0 / M_PI;
      f << family << "_" << axis << ":\n";
      f << "  N_raw: " << n.random_walk << "\n";
      f << "  K_raw: " << n.rate_random_walk << "\n";
      f << "  B_raw: " << n.bias_instability << "\n";
      f << "  B_tau_s: " << n.bias_instability_tau_s << "\n";
      f << "  B_tau_h: " << (n.bias_instability_tau_s / 3600.0) << "\n";
      if (is_gyro_family) {
        f << "  N_unit_raw: rad/s/sqrt(Hz)\n";
        f << "  K_unit_raw: rad/s*sqrt(Hz)\n";
        f << "  B_unit_raw: rad/s\n";
        f << "  N_converted: " << (rad2deg * n.random_walk * 60.0)
          << "  # deg/sqrt(h)\n";
        f << "  K_converted: " << (rad2deg * n.rate_random_walk / 60.0)
          << "  # deg/s*sqrt(h) per ErrorModel.m column convention\n";
        f << "  B_converted: " << (rad2deg * n.bias_instability * 3600.0)
          << "  # deg/h\n";
      } else {
        f << "  N_unit_raw: (m/s^2)/sqrt(Hz)\n";
        f << "  K_unit_raw: (m/s^2)*sqrt(Hz)\n";
        f << "  B_unit_raw: m/s^2\n";
        f << "  N_converted: " << (n.random_walk * 60.0)
          << "  # (m/s)/sqrt(h)\n";
        f << "  K_converted: " << (n.rate_random_walk / 60.0)
          << "  # (m/s^2)/sqrt(h) per ErrorModel.m column convention\n";
        f << "  B_converted: " << (n.bias_instability * 100000.0)
          << "  # mGal\n";
      }
      f << "  fit_ok: { N: "  << (n.random_walk_ok() ? "true" : "false")
        << ", K: "             << (n.rate_random_walk_ok() ? "true" : "false")
        << ", B: "             << (n.bias_ok() ? "true" : "false") << " }\n";
    };
    emit("gyro",  "x", a.gyro_x_noise,  true);
    emit("gyro",  "y", a.gyro_y_noise,  true);
    emit("gyro",  "z", a.gyro_z_noise,  true);
    emit("accel", "x", a.accel_x_noise, false);
    emit("accel", "y", a.accel_y_noise, false);
    emit("accel", "z", a.accel_z_noise, false);
    f << "warnings:\n";
    if (a.warnings.empty()) {
      f << "  []\n";
    } else {
      for (const auto& w : a.warnings) {
        f << "  - " << w << "\n";
      }
    }
  }

  // --- diagnostics.yaml + artifacts.yaml ------------------------------------
  auto imu_diag = common::build_imu_diagnostics(dataset, loaded.value().metadata);
  mscal::Diagnostics diag_doc;
  diag_doc.has_imu = true;
  diag_doc.imu     = imu_diag;
  const auto diag_path = (fs::path{out_dir} / "diagnostics.yaml").string();
  if (auto s = mscal::io::save_diagnostics_to_file(diag_doc, diag_path); !s.ok()) {
    std::cerr << "imu-allan-debug: failed to write " << diag_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }
  mscal::ArtifactIndex artifacts;
  artifacts.calibration_type = "imu_allan";
  artifacts.sensor_id        = dataset.sensor_id.id();
  artifacts.out_dir          = out_dir;
  artifacts.named["allan_curve"]         = "allan_curve.csv";
  artifacts.named["allan_noise_summary"] = "allan_noise_summary.yaml";
  artifacts.named["diagnostics"]         = "diagnostics.yaml";
  const auto art_path =
      (fs::path{out_dir} / "artifacts.yaml").string();
  if (auto s = mscal::io::save_artifact_index_to_file(artifacts, art_path);
      !s.ok()) {
    std::cerr << "imu-allan-debug: failed to write " << art_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  std::cout
      << "imu-allan-debug\n"
      << "  input               : " << imu_path << "\n"
      << "  sensor              : " << dataset.sensor_id.to_string() << "\n"
      << "  sample_count        : " << a.sample_count << "\n"
      << "  sample_interval_s   : " << a.sample_interval_s << "\n"
      << "  sample_rate_hz      : " << a.sample_rate_hz << "\n"
      << "  cluster_sizes       : " << a.gyro_x.tau_s.size() << "\n"
      << "  warnings            : " << a.warnings.size() << "\n"
      << "  artifacts           : allan_curve.csv, "
                                       "allan_noise_summary.yaml,\n"
      << "                        diagnostics.yaml, artifacts.yaml\n"
      << "  out_dir             : " << out_dir << "\n";
  return static_cast<int>(ExitCode::Ok);
}

std::string generate_run_id() {
  const auto now = std::chrono::system_clock::now().time_since_epoch().count();
  std::ostringstream oss;
  oss << "run-" << std::hex << static_cast<unsigned long long>(now & 0xffffff);
  return oss.str();
}

// imu-calibrate: production Allan-variance calibration (M2b).
int run_imu_calibrate(const std::string& imu_path,
                      const std::string& imu_format,
                      const std::string& sensor_id_str,
                      const std::string& out_dir,
                      const std::string& run_id_in,
                      const std::string& profile_str,
                      std::size_t allan_max_num_m) {
  namespace fs     = std::filesystem;
  namespace common = mscal::adapters::common;
  namespace ic     = mscal::calibration::imu_calibration;

  if (imu_path.empty()) {
    std::cerr << "imu-calibrate: --imu is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "imu-calibrate: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (!fs::exists(imu_path)) {
    std::cerr << "imu-calibrate: IMU input not found: " << imu_path << "\n";
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "imu-calibrate: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto registry = make_default_imu_registry();
  common::ImuDataSourceConfig src;
  src.input_path       = imu_path;
  src.sensor_id        = sensor_id_str;
  src.requested_format = imu_format.empty() ? std::string{"auto"} : imu_format;
  auto loaded = common::load_imu_dataset(registry, src);
  if (!loaded.ok()) {
    std::cerr << "imu-calibrate: " << loaded.error().message() << "\n";
    const auto code = loaded.code();
    if (code == mscal::ErrorCode::InvalidArgument) {
      std::cerr << "imu-calibrate: supported --imu-format values: auto, csv, "
                   "euroc_imu\n";
    }
    return static_cast<int>(exit_code_for(code));
  }

  const auto& dataset  = loaded.value().dataset;
  auto imu_diag        = common::build_imu_diagnostics(dataset, loaded.value().metadata);

  ic::ImuCalibrationOptions opt;
  opt.run_id          = run_id_in.empty() ? generate_run_id() : run_id_in;
  opt.input_path      = imu_path;
  opt.sensor_id       = sensor_id_str;
  opt.profile         = ic::parse_quality_profile(profile_str);
  opt.allan_max_num_m = allan_max_num_m;

  auto computed = ic::run_imu_calibration(dataset, imu_diag, opt);
  if (!computed.ok()) {
    std::cerr << "imu-calibrate: " << computed.error().message() << "\n";
    return static_cast<int>(exit_code_for(computed.code()));
  }

  auto output = computed.value();
  if (auto s = ic::write_imu_calibration_artifacts(out_dir, output); !s.ok()) {
    std::cerr << "imu-calibrate: " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  if (output.quality.status == mscal::QualityStatus::Failed) {
    std::cerr << "imu-calibrate: quality gate failed (profile="
              << profile_str << ").\n";
    for (const auto& r : output.quality.rejections) {
      std::cerr << "  [" << r.code << "] " << r.reason << "\n";
    }
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  std::cout
      << "imu-calibrate\n"
      << "  input               : " << imu_path << "\n"
      << "  run_id              : " << output.result.run_id << "\n"
      << "  sensor              : " << dataset.sensor_id.to_string() << "\n"
      << "  sample_count        : " << output.result.sample_count << "\n"
      << "  sample_rate_hz      : " << output.result.sample_rate_hz << "\n"
      << "  quality             : "
      << mscal::quality_status_name(output.quality.status) << "\n"
      << "  artifacts           : result.yaml, quality.yaml, diagnostics.yaml,\n"
      << "                        allan_curve.csv, allan_noise_summary.csv,\n"
      << "                        artifacts.yaml\n"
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
      "Inspect an IMU or image dataset and write diagnostics.yaml.");
  std::string inspect_imu;
  std::string inspect_imu_format = "auto";
  std::string inspect_images;
  std::string inspect_image_format = "auto";
  std::string inspect_timestamp_source;
  std::string inspect_timestamp_file;
  std::string inspect_target_config;
  std::string inspect_sensor_id = "imu0";
  std::string inspect_out;
  inspect->add_option("--imu",        inspect_imu,
                      "Path to IMU dataset (CSV today; more formats land "
                      "as new adapters)");
  inspect->add_option("--imu-format", inspect_imu_format,
                      "IMU adapter to use (auto|csv|euroc_imu). Default: auto.")
      ->capture_default_str();
  inspect->add_option("--images", inspect_images,
                      "Path to image directory (image_folder adapter)");
  inspect->add_option("--image-format", inspect_image_format,
                      "Camera adapter (auto|image_folder|euroc_camera). "
                      "Default: auto.")
      ->capture_default_str();
  inspect->add_option("--timestamp-source", inspect_timestamp_source,
                      "Frame timestamp source (none|sidecar_csv). "
                      "Default: none (placeholder timestamps).");
  inspect->add_option("--timestamp-file", inspect_timestamp_file,
                      "Sidecar CSV path (filename,t). With --timestamp-file "
                      "and no --timestamp-source, sidecar_csv is inferred.");
  inspect->add_option("--target-config", inspect_target_config,
                      "Kalibr-style target-config YAML to validate and print "
                      "(standalone only; use detect-targets-debug for detection)");
  inspect->add_option("--sensor-id",  inspect_sensor_id,
                      "Sensor id for the dataset input")
      ->capture_default_str();
  inspect->add_option("--out",        inspect_out, "Output directory");
  inspect->callback([&]() {
    if (!inspect_target_config.empty()) {
      const bool has_imu    = !inspect_imu.empty();
      const bool has_images = !inspect_images.empty();
      if (has_imu || has_images) {
        std::cerr << "inspect-dataset: --target-config with --images/--imu is "
                     "not yet implemented; use detect-targets-debug for target "
                     "detection\n";
        std::exit(static_cast<int>(ExitCode::UserError));
      }
      if (!inspect_out.empty()) {
        std::cerr << "inspect-dataset: --target-config is stdout-only; "
                     "--out is not supported in this mode.\n";
        std::exit(static_cast<int>(ExitCode::UserError));
      }
      namespace td = mscal::backend::target_detection;
      auto parsed = td::load_target_config_from_file(inspect_target_config);
      if (!parsed.ok()) {
        std::cerr << "inspect-dataset: " << parsed.error().message() << "\n";
        const auto ec = parsed.error().code();
        if (ec == mscal::ErrorCode::TargetConfigInvalid ||
            ec == mscal::ErrorCode::TargetTypeUnsupported) {
          std::exit(static_cast<int>(ExitCode::UserError));
        }
        std::exit(static_cast<int>(exit_code_for(ec)));
      }
      const auto& tc = parsed.value();
      std::cout << "inspect-dataset (target-config)\n"
                << "  path            : " << inspect_target_config << "\n";
      if (const auto* ac = std::get_if<mscal::AprilGridConfig>(&tc)) {
        std::cout << "  target_type     : aprilgrid\n"
                  << "  tag_rows        : " << ac->tag_rows << "\n"
                  << "  tag_cols        : " << ac->tag_cols << "\n"
                  << "  tag_size_m      : " << ac->tag_size_m << "\n"
                  << "  tag_spacing     : " << ac->tag_spacing << "\n"
                  << "  tag_family      : " << ac->tag_family << "\n";
      } else if (const auto* cc = std::get_if<mscal::CheckerboardConfig>(&tc)) {
        std::cout << "  target_type     : checkerboard\n"
                  << "  checkerboard_rows : " << cc->rows << "\n"
                  << "  checkerboard_cols : " << cc->cols << "\n"
                  << "  square_size_m   : " << cc->square_size_m << "\n";
      } else {
        std::cerr << "inspect-dataset: internal error: unknown target type.\n";
        std::exit(static_cast<int>(ExitCode::Internal));
      }
      std::exit(static_cast<int>(ExitCode::Ok));
    }
    const bool has_imu    = !inspect_imu.empty();
    const bool has_images = !inspect_images.empty();
    if (has_imu && has_images) {
      std::cerr << "inspect-dataset: provide --imu or --images, not both.\n";
      std::exit(static_cast<int>(ExitCode::UserError));
    }
    if (has_images) {
      std::exit(run_inspect_dataset_images(
          inspect_images, inspect_image_format, inspect_timestamp_source,
          inspect_timestamp_file, inspect_sensor_id, inspect_out));
    }
    if (has_imu) {
      std::exit(run_inspect_dataset_imu(inspect_imu, inspect_imu_format,
                                        inspect_sensor_id, inspect_out));
    }
    std::cerr << "inspect-dataset: provide --imu or --images.\n";
    std::exit(static_cast<int>(ExitCode::UserError));
  });

  // -- imu-allan-debug (M2a, MATLAB-compatible) -----------------------------
  //
  // Debug command that exercises the new Allan-variance backend end to
  // end. Intentionally separate from imu-calibrate, which remains the
  // production entry point and will land in M2b once quality gates,
  // run_id propagation, and full report generation are wired.
  auto* allan = app.add_subcommand(
      "imu-allan-debug",
      "Run MATLAB-compatible Allan-variance on an IMU dataset and "
      "dump curves + noise summary (M2a debug surface).");
  std::string allan_imu;
  std::string allan_imu_format = "auto";
  std::string allan_sensor_id  = "imu0";
  std::string allan_out;
  allan->add_option("--imu",        allan_imu,
                    "Path to IMU dataset");
  allan->add_option("--imu-format", allan_imu_format,
                    "IMU adapter to use (auto|csv|euroc_imu). Default: auto.")
      ->capture_default_str();
  allan->add_option("--sensor-id",  allan_sensor_id,
                    "Sensor id for the IMU input")
      ->capture_default_str();
  allan->add_option("--out",        allan_out, "Output directory");
  allan->callback([&]() {
    std::exit(run_imu_allan_debug(allan_imu, allan_imu_format,
                                  allan_sensor_id, allan_out));
  });

  // -- imu-calibrate (M2b production) ---------------------------------------
  auto* imu = app.add_subcommand(
      "imu-calibrate",
      "Compute Allan deviation and fit IMU noise model (MATLAB-compatible).");
  std::string imu_path;
  std::string imu_format = "auto";
  std::string imu_sensor_id = "imu0";
  std::string imu_out;
  std::string imu_run_id;
  std::string imu_profile = "default";
  std::size_t imu_allan_max_num_m = 100;
  imu->add_option("--imu", imu_path, "Path to IMU dataset")->required();
  imu->add_option("--imu-format", imu_format,
                  "IMU adapter (auto|csv|euroc_imu). Default: auto.")
      ->capture_default_str();
  imu->add_option("--sensor-id", imu_sensor_id, "Sensor identifier")
      ->capture_default_str();
  imu->add_option("--out", imu_out, "Output directory")->required();
  imu->add_option("--run-id", imu_run_id,
                  "Run identifier (auto-generated when omitted)");
  imu->add_option("--profile", imu_profile,
                  "Quality profile (default|relaxed). Default: default.")
      ->capture_default_str();
  imu->add_option("--allan-max-num-m", imu_allan_max_num_m,
                  "Allan cluster-size density (MATLAB maxNumM). Default: 100.")
      ->capture_default_str();
  imu->callback([&]() {
    std::exit(run_imu_calibrate(imu_path, imu_format, imu_sensor_id, imu_out,
                                imu_run_id, imu_profile, imu_allan_max_num_m));
  });

  // -- detect-targets-debug (M3h checkerboard / M5at aprilgrid debug) ----------
  auto* detect_dbg = app.add_subcommand(
      "detect-targets-debug",
      "Run calibration-target detection on an image folder (debug).");
  std::string dbg_images;
  std::string dbg_image_format = "auto";
  std::string dbg_sensor_id    = "cam0";
  std::string dbg_target       = "checkerboard";
  int         dbg_cb_rows      = 0;
  int         dbg_cb_cols      = 0;
  double      dbg_square_size  = 0.0;
  int         dbg_ag_rows      = 0;
  int         dbg_ag_cols      = 0;
  double      dbg_ag_size      = 0.0;
  double      dbg_ag_spacing   = 0.0;
  std::string dbg_ag_family    = "tag36h11";
  std::string dbg_detector            = "";
  std::string dbg_checkerboard_profile = "default";
  std::string dbg_target_config        = "";
  std::string dbg_out;
  detect_dbg->add_option("--images", dbg_images,
                         "Path to image directory")->required();
  detect_dbg->add_option("--image-format", dbg_image_format,
                         "Camera adapter (auto|image_folder|euroc_camera). "
                         "Default: auto.")
      ->capture_default_str();
  detect_dbg->add_option("--sensor-id", dbg_sensor_id,
                         "Camera sensor id")->capture_default_str();
  auto* opt_target = detect_dbg->add_option(
      "--target", dbg_target, "Target type (checkerboard|aprilgrid). "
                              "Inferred from --target-config when omitted.")
      ->capture_default_str();
  detect_dbg->add_option(
      "--target-config", dbg_target_config,
      "Kalibr-style target-config YAML (AprilGrid and Checkerboard). Supplies "
      "target geometry instead of manual geometry flags; cannot be combined with them.");
  auto* opt_cb_rows = detect_dbg->add_option(
      "--checkerboard-rows", dbg_cb_rows,
      "Inner corner rows (OpenCV pattern height; checkerboard target)");
  auto* opt_cb_cols = detect_dbg->add_option(
      "--checkerboard-cols", dbg_cb_cols,
      "Inner corner columns (OpenCV pattern width; checkerboard target)");
  auto* opt_square = detect_dbg->add_option(
      "--square-size", dbg_square_size,
      "Checkerboard square size in meters (checkerboard target)");
  auto* opt_ag_rows = detect_dbg->add_option(
      "--aprilgrid-tag-rows", dbg_ag_rows,
      "AprilGrid tag rows (aprilgrid target)");
  auto* opt_ag_cols = detect_dbg->add_option(
      "--aprilgrid-tag-cols", dbg_ag_cols,
      "AprilGrid tag columns (aprilgrid target)");
  auto* opt_ag_size = detect_dbg->add_option(
      "--aprilgrid-tag-size", dbg_ag_size,
      "AprilGrid tag size in meters (aprilgrid target)");
  auto* opt_ag_spacing = detect_dbg->add_option(
      "--aprilgrid-tag-spacing", dbg_ag_spacing,
      "AprilGrid tag spacing ratio gap/size (aprilgrid target)");
  auto* opt_ag_family = detect_dbg->add_option(
      "--aprilgrid-family", dbg_ag_family,
      "AprilGrid tag family (tag36h11). Default: tag36h11.")
      ->capture_default_str();
  detect_dbg->add_option("--detector", dbg_detector,
                         "Detector backend (opencv_checkerboard|"
                         "apriltag_aprilgrid). Default: by target.");
  detect_dbg
      ->add_option("--checkerboard-profile", dbg_checkerboard_profile,
                   "Checkerboard findChessboardCorners profile "
                   "(default|robust). Default: default.")
      ->capture_default_str();
  detect_dbg->add_option("--out", dbg_out, "Output directory")->required();
  detect_dbg->callback([&]() {
    const bool target_flag_set = opt_target->count() > 0;
    const bool geometry_flags_set =
        opt_cb_rows->count() > 0 || opt_cb_cols->count() > 0 ||
        opt_square->count() > 0 || opt_ag_rows->count() > 0 ||
        opt_ag_cols->count() > 0 || opt_ag_size->count() > 0 ||
        opt_ag_spacing->count() > 0 || opt_ag_family->count() > 0;
    std::exit(mscal::cli::run_detect_targets_debug(
        dbg_images, dbg_image_format, dbg_sensor_id, dbg_target, dbg_cb_rows,
        dbg_cb_cols, dbg_square_size, dbg_ag_rows, dbg_ag_cols, dbg_ag_size,
        dbg_ag_spacing, dbg_ag_family, dbg_detector, dbg_checkerboard_profile,
        dbg_out, dbg_target_config, target_flag_set, geometry_flags_set));
  });

  // -- select-target-observations (M5aq: subset target_observations.yaml) -----
  auto* select_obs = app.add_subcommand(
      "select-target-observations",
      "Select a deterministic subset of views from target_observations.yaml.");
  std::string sel_observations;
  std::string sel_out;
  std::string sel_strategy = "uniform_by_observation_order";
  std::size_t sel_max_views = 0;
  select_obs->add_option("--observations", sel_observations,
                         "Input mscal.target_observations.v1.yaml")->required();
  select_obs->add_option("--out", sel_out, "Output directory")->required();
  select_obs->add_option("--strategy", sel_strategy,
                         "Selection strategy: uniform_by_observation_order | "
                         "uniform_by_frame_index | uniform_by_timestamp")
      ->capture_default_str();
  select_obs->add_option("--max-views", sel_max_views,
                         "Maximum views to select (must be > 0)")->required();
  select_obs->callback([&]() {
    std::exit(mscal::cli::run_select_target_observations(
        sel_observations, sel_out, sel_strategy, sel_max_views));
  });

  // -- camera-calibrate (M4e: observations YAML → intrinsics + reports) ------
  auto* camera = app.add_subcommand(
      "camera-calibrate",
      "Calibrate pinhole intrinsics from mscal.target_observations.v1.yaml. "
      "Does not load image folders or run target detection.");
  std::string cam_observations;
  int         cam_image_width  = 0;
  int         cam_image_height = 0;
  std::string cam_camera_config;
  std::string cam_out;
  std::string cam_solver       = "opencv_pinhole";
  std::string cam_camera_model = "pinhole";
  std::string cam_profile      = "default";
  std::string cam_sensor_id;
  camera->add_option("--observations", cam_observations,
                     "REQUIRED. Path to mscal.target_observations.v1.yaml "
                     "(from detect-targets or an external export).")
      ->required();
  camera->add_option("--image-width", cam_image_width,
                     "Image width in pixels. Required unless --camera-config "
                     "is provided.");
  camera->add_option("--image-height", cam_image_height,
                     "Image height in pixels. Required unless --camera-config "
                     "is provided.");
  camera->add_option("--camera-config", cam_camera_config,
                     "Path to a EuRoC/Kalibr sensor.yaml. Reads "
                     "resolution: [width, height] to supply image dimensions. "
                     "If --image-width/--image-height are also given they "
                     "must match the YAML resolution.");
  camera->add_option("--out", cam_out,
                     "Output directory (created if missing). Writes "
                     "result.yaml, quality.yaml, reprojection_report.yaml, "
                     "and artifacts.yaml (overwrites those names if present).")
      ->required();
  camera->add_option("--solver", cam_solver,
                     "Intrinsics solver. Default: opencv_pinhole.")
      ->capture_default_str();
  camera->add_option("--camera-model", cam_camera_model,
                     "Camera model for the solver. Default: pinhole (radtan).")
      ->capture_default_str();
  camera->add_option("--profile", cam_profile,
                     "Quality gate profile: default | relaxed. "
                     "Default: default.")
      ->capture_default_str();
  camera->add_option("--sensor-id", cam_sensor_id,
                     "Optional. If set, must match sensor_id in the "
                     "observations YAML.");
  camera->callback([&]() {
    std::exit(mscal::cli::run_camera_calibrate(
        cam_observations, cam_image_width, cam_image_height, cam_camera_config,
        cam_out, cam_solver, cam_camera_model, cam_profile, cam_sensor_id));
  });

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError& e) {
    return app.exit(e);
  }

  return static_cast<int>(ExitCode::Ok);
}

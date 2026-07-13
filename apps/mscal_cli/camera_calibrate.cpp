// camera-calibrate — target_observations.yaml → intrinsics + quality + reprojection.

#include "camera_calibrate.hpp"

#include <filesystem>
#include <iostream>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

#include <mscal/backend/opencv_detectors/image_sharpness.hpp>
#include <mscal/backend/opencv_intrinsics/opencv_camera_intrinsics_solver.hpp>
#include <mscal/backend/opencv_intrinsics/opencv_camera_reprojection_report.hpp>
#include <mscal/backend/opencv_intrinsics/opencv_camera_reprojection_residual_report.hpp>
#include <mscal/calibration/camera_intrinsics/camera_calibration_report_markdown.hpp>
#include <mscal/calibration/camera_intrinsics/camera_dataset_preflight.hpp>
#include <mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp>
#include <mscal/calibration/camera_intrinsics/camera_quality_diagnostics.hpp>
#include <mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp>
#include <mscal/calibration/camera_intrinsics/camera_reprojection_residuals_yaml.hpp>
#include <mscal/calibration/camera_intrinsics/camera_intrinsics_result_yaml.hpp>
#include <mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp>
#include <mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp>
#include <mscal/calibration/camera_intrinsics/target_observations_reader.hpp>
#include <mscal/core/error_codes.hpp>
#include <mscal/core/status.hpp>
#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>
#include <mscal/reports/quality_report.hpp>

namespace mscal::cli {
namespace {

namespace ci = mscal::calibration::camera_intrinsics;
namespace fs = std::filesystem;
namespace ocv = mscal::backend::opencv_intrinsics;

constexpr const char* kCmd = "camera-calibrate";

// Parse resolution: [width, height] from a EuRoC/Kalibr sensor.yaml.
// Returns (width, height) on success; exits via Status on error.
struct SensorResolution { int width; int height; };

Expected<SensorResolution> parse_sensor_yaml_resolution(const std::string& path) {
  if (!fs::exists(path)) {
    return Status::fail(ErrorCode::IoError,
                        "failed to read camera config: " + path + ": file not found");
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path + ": " + e.what());
  }
  if (!root.IsMap()) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path +
                            ": root must be a YAML map");
  }
  const YAML::Node res = root["resolution"];
  if (!res) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path +
                            ": resolution must be [width, height]");
  }
  if (!res.IsSequence() || res.size() != 2) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path +
                            ": resolution must be [width, height]");
  }
  int w = 0, h = 0;
  try {
    w = res[0].as<int>();
    h = res[1].as<int>();
  } catch (const std::exception&) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path +
                            ": resolution must be [width, height]");
  }
  if (w <= 0 || h <= 0) {
    return Status::fail(ErrorCode::ParseError,
                        "invalid camera config in " + path +
                            ": resolution must be [width, height]");
  }
  return SensorResolution{w, h};
}

enum class ExitCode : int {
  Ok                 = 0,
  UserError          = 1,
  DatasetError       = 2,
  QualityGateFailure = 3,
  BackendUnavailable = 4,
  Internal           = 5,
};

void log_error(const char* phase, const std::string& message) {
  std::cerr << kCmd << " (" << phase << "): " << message << "\n";
}

void log_done(const std::string& message) {
  std::cout << kCmd << " (done): " << message << "\n";
}

ExitCode exit_code_for(mscal::ErrorCode c) {
  using mscal::ErrorCode;
  switch (c) {
    case ErrorCode::Ok:                          return ExitCode::Ok;
    case ErrorCode::UserError:
    case ErrorCode::InvalidArgument:             return ExitCode::UserError;
    case ErrorCode::IoError:
    case ErrorCode::DatasetError:
    case ErrorCode::ParseError:
    case ErrorCode::SchemaMismatch:
    case ErrorCode::TargetTypeUnsupported:
    case ErrorCode::TargetConfigInvalid:         return ExitCode::DatasetError;
    case ErrorCode::QualityGateFailure:
    case ErrorCode::IntrinsicsBackendFailed:
    case ErrorCode::InsufficientObservations:
    case ErrorCode::CoverageInsufficient:        return ExitCode::QualityGateFailure;
    case ErrorCode::BackendUnavailable:
    case ErrorCode::CapabilityMissing:
    case ErrorCode::TargetDetectorUnavailable:
    case ErrorCode::AprilgridDetectorUnavailable: return ExitCode::BackendUnavailable;
    case ErrorCode::CameraModelUnsupported:      return ExitCode::UserError;
    default:                                     return ExitCode::Internal;
  }
}

ci::CameraIntrinsicsSolverRegistry make_solver_registry() {
  ci::CameraIntrinsicsSolverRegistry registry;
  backend::opencv_intrinsics::register_opencv_camera_intrinsics_solver(registry);
  return registry;
}

bool sensor_id_matches_cli(const SensorId& from_yaml,
                           const std::string& sensor_id_cli) {
  if (sensor_id_cli.empty()) return true;
  return from_yaml.kind() == SensorKind::Camera && from_yaml.id() == sensor_id_cli;
}

}  // namespace

int run_camera_calibrate(const std::string& observations_path,
                         int                image_width,
                         int                image_height,
                         const std::string& camera_config_path,
                         const std::string& out_dir,
                         const std::string& solver_name,
                         const std::string& camera_model,
                         const std::string& profile_name,
                         const std::string& sensor_id_cli) {
  if (observations_path.empty()) {
    log_error("arguments", "--observations is required.");
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    log_error("arguments", "--out is required.");
    return static_cast<int>(ExitCode::UserError);
  }

  // --- Resolve image dimensions from explicit flags or --camera-config -------
  const bool has_width  = (image_width > 0);
  const bool has_height = (image_height > 0);
  const bool has_config = !camera_config_path.empty();

  if (has_width != has_height) {
    log_error("arguments",
              "--image-width and --image-height must be provided together.");
    return static_cast<int>(ExitCode::UserError);
  }

  int resolved_width  = image_width;
  int resolved_height = image_height;

  if (!has_width) {
    // Neither explicit dimension provided.
    if (!has_config) {
      log_error("arguments",
                "provide either --image-width/--image-height or --camera-config.");
      return static_cast<int>(ExitCode::UserError);
    }
    auto res = parse_sensor_yaml_resolution(camera_config_path);
    if (!res.ok()) {
      log_error("dataset", res.error().message());
      return static_cast<int>(ExitCode::DatasetError);
    }
    resolved_width  = res.value().width;
    resolved_height = res.value().height;
  } else if (has_config) {
    // Both explicit dimensions and --camera-config: they must agree.
    auto res = parse_sensor_yaml_resolution(camera_config_path);
    if (!res.ok()) {
      log_error("dataset", res.error().message());
      return static_cast<int>(ExitCode::DatasetError);
    }
    if (res.value().width != image_width || res.value().height != image_height) {
      log_error("arguments",
                "explicit image dimensions do not match --camera-config resolution ("
                    + std::to_string(res.value().width) + "x"
                    + std::to_string(res.value().height) + " vs "
                    + std::to_string(image_width) + "x"
                    + std::to_string(image_height) + ").");
      return static_cast<int>(ExitCode::UserError);
    }
  }

  auto profile_parsed = ci::parse_camera_calibration_quality_profile(profile_name);
  if (!profile_parsed.ok()) {
    log_error("arguments", profile_parsed.error().message());
    return static_cast<int>(ExitCode::UserError);
  }

  if (!fs::exists(observations_path)) {
    log_error("dataset",
              "failed to read target observations: " + observations_path +
                  ": file not found");
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    log_error("arguments",
              "cannot create --out '" + out_dir + "': " + ec.message());
    return static_cast<int>(ExitCode::UserError);
  }

  auto doc = ci::read_target_observations_yaml(observations_path);
  if (!doc.ok()) {
    log_error("dataset",
              "invalid target observations in " + observations_path + ": " +
                  doc.error().message());
    return static_cast<int>(exit_code_for(doc.error().code()));
  }

  if (!sensor_id_matches_cli(doc.value().sensor_id, sensor_id_cli)) {
    log_error("arguments",
              "--sensor-id '" + sensor_id_cli + "' does not match observations "
              "sensor_id '" + doc.value().sensor_id.to_string() + "'.");
    return static_cast<int>(ExitCode::UserError);
  }

  if (doc.value().observations.empty()) {
    log_error("dataset",
              "no target observations available for calibration");
    return static_cast<int>(ExitCode::DatasetError);
  }

  // M7b dataset preflight: advisory-only diagnostics computed from the parsed
  // observations before solving. Never alters the request or solver inputs.
  auto preflight_input = ci::make_camera_preflight_input(
      doc.value(), resolved_width, resolved_height);
  for (auto& view : preflight_input.views) {
    if (view.frame_path.empty()) {
      continue;
    }
    // Optional sharpness: only when the referenced image file is readable.
    auto sharp = backend::opencv_detectors::compute_image_sharpness(
        view.frame_path);
    if (sharp.ok()) {
      view.sharpness = sharp.value();
    }
  }
  const auto preflight = ci::compute_camera_dataset_preflight(preflight_input);

  auto req = ci::make_camera_intrinsics_request(doc.value(), resolved_width,
                                                resolved_height, camera_model);
  if (!req.ok()) {
    log_error("internal", req.error().message());
    return static_cast<int>(exit_code_for(req.error().code()));
  }

  if (auto validated = ci::validate_camera_intrinsics_request(req.value());
      !validated.ok()) {
    log_error("validation", validated.message());
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  auto registry = make_solver_registry();
  auto solver   = registry.resolve_solver(solver_name);
  if (!solver.ok()) {
    log_error("solver", solver.error().message());
    return static_cast<int>(exit_code_for(solver.error().code()));
  }

  auto solved = solver.value()->solve(req.value());
  if (!solved.ok()) {
    log_error("solver", solved.error().message());
    return static_cast<int>(exit_code_for(solved.error().code()));
  }

  const auto& result = solved.value();
  if (!result.success) {
    log_error("solver", "solver reported failure.");
    for (const auto& r : result.rejection_reasons) {
      std::cerr << "  " << r << "\n";
    }
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  const auto result_path = (fs::path{out_dir} / "result.yaml").string();
  const auto quality_path =
      (fs::path{out_dir} / "quality.yaml").string();
  const auto reproj_path =
      (fs::path{out_dir} / "reprojection_report.yaml").string();
  const auto residuals_path =
      (fs::path{out_dir} / "reprojection_residuals.yaml").string();
  const auto report_md_path =
      (fs::path{out_dir} / "calibration_report.md").string();
  const auto view_quality_path =
      (fs::path{out_dir} / "view_quality.csv").string();
  const auto quality_summary_path =
      (fs::path{out_dir} / "quality_summary.yaml").string();
  const auto dataset_view_quality_path =
      (fs::path{out_dir} / "dataset_view_quality.csv").string();
  const auto dataset_quality_summary_path =
      (fs::path{out_dir} / "dataset_quality_summary.yaml").string();
  const auto art_path = (fs::path{out_dir} / "artifacts.yaml").string();

  auto reproj = ocv::compute_camera_reprojection_report_opencv(req.value(), result);
  const ci::CameraReprojectionReport* reproj_ptr = nullptr;
  ci::CameraReprojectionReport         reproj_storage;
  if (reproj.ok()) {
    reproj_storage = reproj.value();
    reproj_ptr     = &reproj_storage;
  }

  auto residuals =
      ocv::compute_camera_reprojection_residual_report_opencv(req.value(), result);
  ci::CameraReprojectionResidualReport residuals_storage;
  if (residuals.ok()) {
    residuals_storage = residuals.value();
  }

  const ci::CameraReprojectionResidualReport* residual_ptr = nullptr;
  if (residuals.ok()) {
    residual_ptr = &residuals_storage;
  }

  // M7a diagnostics are derived from the reprojection report only; they never
  // feed back into the solver or the quality gates.
  ci::CameraQualityDiagnostics        diagnostics_storage;
  const ci::CameraQualityDiagnostics* diagnostics_ptr = nullptr;
  if (reproj_ptr != nullptr) {
    diagnostics_storage = ci::compute_camera_quality_diagnostics(*reproj_ptr);
    diagnostics_ptr     = &diagnostics_storage;
  }

  auto quality = ci::evaluate_camera_intrinsics_quality(
      result, profile_parsed.value(), reproj_ptr, residual_ptr);
  if (!reproj.ok()) {
    log_error("solver",
              "reprojection report generation failed: " +
                  reproj.error().message());
    quality.warnings.push_back(
        "reprojection report unavailable: " + reproj.error().message());
    if (quality.status == QualityStatus::Passed) {
      quality.status = QualityStatus::PassedWithWarnings;
    }
  }
  if (!residuals.ok()) {
    log_error("solver",
              "reprojection residuals generation failed: " +
                  residuals.error().message());
    quality.warnings.push_back(
        "reprojection residuals unavailable: " + residuals.error().message());
    if (quality.status == QualityStatus::Passed) {
      quality.status = QualityStatus::PassedWithWarnings;
    }
  }

  if (auto s = ci::save_camera_intrinsics_result_to_file(result, result_path);
      !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  result_path + ": " + s.message());
    return static_cast<int>(exit_code_for(s.code()));
  }

  if (auto s = ci::save_camera_intrinsics_quality_to_file(quality, quality_path);
      !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  quality_path + ": " + s.message());
    return static_cast<int>(exit_code_for(s.code()));
  }

  bool artifact_io_failed = false;

  bool reproj_written = false;
  if (reproj.ok()) {
    if (auto s = ci::save_camera_reprojection_report_to_file(reproj_storage,
                                                            reproj_path);
        !s.ok()) {
      log_error("artifacts",
                "failed to write calibration artifacts to " + out_dir + ": " +
                    reproj_path + ": " + s.message());
      artifact_io_failed = true;
    } else {
      reproj_written = true;
    }
  }

  bool residuals_written = false;
  if (residuals.ok()) {
    if (auto s = ci::save_camera_reprojection_residual_report_to_file(
            residuals_storage, residuals_path);
        !s.ok()) {
      log_error("artifacts",
                "failed to write calibration artifacts to " + out_dir + ": " +
                    residuals_path + ": " + s.message());
      artifact_io_failed = true;
    } else {
      residuals_written = true;
    }
  }

  bool dataset_view_quality_written = false;
  bool dataset_quality_summary_written = false;
  if (auto s = ci::save_camera_dataset_view_quality_csv_to_file(
          preflight, dataset_view_quality_path);
      !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  dataset_view_quality_path + ": " + s.message());
    artifact_io_failed = true;
  } else {
    dataset_view_quality_written = true;
  }
  if (auto s = ci::save_camera_dataset_quality_summary_to_file(
          preflight, dataset_quality_summary_path);
      !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  dataset_quality_summary_path + ": " + s.message());
    artifact_io_failed = true;
  } else {
    dataset_quality_summary_written = true;
  }

  bool view_quality_written = false;
  bool quality_summary_written = false;
  if (diagnostics_ptr != nullptr) {
    if (auto s = ci::save_camera_view_quality_csv_to_file(*diagnostics_ptr,
                                                          view_quality_path);
        !s.ok()) {
      log_error("artifacts",
                "failed to write calibration artifacts to " + out_dir + ": " +
                    view_quality_path + ": " + s.message());
      artifact_io_failed = true;
    } else {
      view_quality_written = true;
    }
    if (auto s = ci::save_camera_quality_summary_to_file(*diagnostics_ptr,
                                                         quality_summary_path);
        !s.ok()) {
      log_error("artifacts",
                "failed to write calibration artifacts to " + out_dir + ": " +
                    quality_summary_path + ": " + s.message());
      artifact_io_failed = true;
    } else {
      quality_summary_written = true;
    }
  }

  bool report_written = false;
  if (auto s = ci::save_camera_calibration_report_markdown_to_file(
          result, quality, reproj_ptr, residual_ptr, report_md_path,
          diagnostics_ptr, &preflight);
      !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  report_md_path + ": " + s.message());
    artifact_io_failed = true;
  } else {
    report_written = true;
  }

  ArtifactIndex artifacts;
  artifacts.out_dir = out_dir;
  artifacts.named["result"]  = "result.yaml";
  artifacts.named["quality"] = "quality.yaml";
  if (reproj_written) {
    artifacts.named["reprojection_report"] = "reprojection_report.yaml";
  }
  if (residuals_written) {
    artifacts.named["reprojection_residuals"] = "reprojection_residuals.yaml";
  }
  if (view_quality_written) {
    artifacts.named["view_quality"] = "view_quality.csv";
  }
  if (quality_summary_written) {
    artifacts.named["quality_summary"] = "quality_summary.yaml";
  }
  if (dataset_view_quality_written) {
    artifacts.named["dataset_view_quality"] = "dataset_view_quality.csv";
  }
  if (dataset_quality_summary_written) {
    artifacts.named["dataset_quality_summary"] = "dataset_quality_summary.yaml";
  }
  if (report_written) {
    artifacts.named["calibration_report"] = "calibration_report.md";
  }
  if (auto s = io::save_artifact_index_to_file(artifacts, art_path); !s.ok()) {
    log_error("artifacts",
              "failed to write calibration artifacts to " + out_dir + ": " +
                  art_path + ": " + s.message());
    return static_cast<int>(exit_code_for(s.code()));
  }

  if (artifact_io_failed) {
    return static_cast<int>(ExitCode::DatasetError);
  }

  bool pipeline_incomplete = !reproj.ok() || !residuals.ok();
  if (pipeline_incomplete) {
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  std::cout << "camera-calibrate\n"
            << "  observations        : " << observations_path << "\n"
            << "  profile             : " << quality.profile << "\n"
            << "  quality_status      : "
            << quality_status_name(quality.status) << "\n"
            << "  sensor              : " << result.sensor_id.to_string()
            << "\n"
            << "  solver              : " << result.solver_name << "\n"
            << "  camera_model        : " << result.camera_model << "\n"
            << "  image_size          : " << result.image_width << "x"
            << result.image_height << "\n"
            << "  view_count          : " << result.view_count << "\n"
            << "  observation_count   : " << result.observation_count << "\n"
            << "  rms_reprojection_px : " << result.rms_reprojection_error
            << "\n"
            << "  result              : " << result_path << "\n"
            << "  quality             : " << quality_path << "\n";
  if (reproj_written) {
    std::cout << "  reprojection_report : " << reproj_path << "\n";
  }
  if (residuals_written) {
    std::cout << "  reprojection_residuals : " << residuals_path << "\n";
  }
  if (view_quality_written) {
    std::cout << "  view_quality        : " << view_quality_path << "\n";
  }
  if (quality_summary_written) {
    std::cout << "  quality_summary     : " << quality_summary_path << "\n";
  }
  if (dataset_view_quality_written) {
    std::cout << "  dataset_view_quality : " << dataset_view_quality_path
              << "\n";
  }
  if (dataset_quality_summary_written) {
    std::cout << "  dataset_quality_summary : " << dataset_quality_summary_path
              << "\n";
  }
  if (report_written) {
    std::cout << "  calibration_report  : " << report_md_path << "\n";
  }
  std::cout << "  artifacts           : " << art_path << "\n";

  if (!ci::camera_calibration_quality_passed(quality)) {
    log_error("quality",
              "calibration completed but quality gates failed; artifacts "
              "were written to " +
                  out_dir);
    log_error("quality",
              "see quality.yaml and calibration_report.md for gate decisions "
              "(exit code 3)");
    for (const auto& r : quality.rejection_reasons) {
      std::cerr << "  " << r << "\n";
    }
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  log_done("camera calibration completed; artifacts written to " + out_dir);
  return static_cast<int>(ExitCode::Ok);
}

}  // namespace mscal::cli

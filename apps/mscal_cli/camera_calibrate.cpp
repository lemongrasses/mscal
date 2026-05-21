// camera-calibrate — target_observations.yaml → opencv_pinhole → result + quality (M4e/M4f).

#include "camera_calibrate.hpp"

#include <filesystem>
#include <iostream>
#include <string>

#include <mscal/backend/opencv_intrinsics/opencv_camera_intrinsics_solver.hpp>
#include <mscal/backend/opencv_intrinsics/opencv_camera_reprojection_report.hpp>
#include <mscal/calibration/camera_intrinsics/camera_intrinsics_quality.hpp>
#include <mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp>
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

enum class ExitCode : int {
  Ok                 = 0,
  UserError          = 1,
  DatasetError       = 2,
  QualityGateFailure = 3,
  BackendUnavailable = 4,
  Internal           = 5,
};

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
                         const std::string& out_dir,
                         const std::string& solver_name,
                         const std::string& camera_model,
                         const std::string& profile_name,
                         const std::string& sensor_id_cli) {
  if (observations_path.empty()) {
    std::cerr << "camera-calibrate: --observations is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "camera-calibrate: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (image_width <= 0 || image_height <= 0) {
    std::cerr << "camera-calibrate: --image-width and --image-height must be "
                 "positive.\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto profile_parsed = ci::parse_camera_calibration_quality_profile(profile_name);
  if (!profile_parsed.ok()) {
    std::cerr << "camera-calibrate: " << profile_parsed.error().message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  if (!fs::exists(observations_path)) {
    std::cerr << "camera-calibrate: observations file not found: "
              << observations_path << "\n";
    return static_cast<int>(ExitCode::DatasetError);
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "camera-calibrate: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto doc = ci::read_target_observations_yaml(observations_path);
  if (!doc.ok()) {
    std::cerr << "camera-calibrate: " << doc.error().message() << "\n";
    return static_cast<int>(exit_code_for(doc.error().code()));
  }

  if (!sensor_id_matches_cli(doc.value().sensor_id, sensor_id_cli)) {
    std::cerr << "camera-calibrate: --sensor-id '" << sensor_id_cli
              << "' does not match observations sensor_id '"
              << doc.value().sensor_id.to_string() << "'.\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto req = ci::make_camera_intrinsics_request(doc.value(), image_width,
                                                image_height, camera_model);
  if (!req.ok()) {
    std::cerr << "camera-calibrate: " << req.error().message() << "\n";
    return static_cast<int>(exit_code_for(req.error().code()));
  }

  if (auto validated = ci::validate_camera_intrinsics_request(req.value());
      !validated.ok()) {
    std::cerr << "camera-calibrate: " << validated.message() << "\n";
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  auto registry = make_solver_registry();
  auto solver   = registry.resolve_solver(solver_name);
  if (!solver.ok()) {
    std::cerr << "camera-calibrate: " << solver.error().message() << "\n";
    return static_cast<int>(exit_code_for(solver.error().code()));
  }

  auto solved = solver.value()->solve(req.value());
  if (!solved.ok()) {
    std::cerr << "camera-calibrate: " << solved.error().message() << "\n";
    return static_cast<int>(exit_code_for(solved.error().code()));
  }

  const auto& result = solved.value();
  if (!result.success) {
    std::cerr << "camera-calibrate: solver reported failure.\n";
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
  const auto art_path = (fs::path{out_dir} / "artifacts.yaml").string();

  if (auto s = ci::save_camera_intrinsics_result_to_file(result, result_path);
      !s.ok()) {
    std::cerr << "camera-calibrate: failed to write " << result_path << ": "
              << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  const auto quality = ci::evaluate_camera_intrinsics_quality(
      result, profile_parsed.value());

  if (auto s = ci::save_camera_intrinsics_quality_to_file(quality, quality_path);
      !s.ok()) {
    std::cerr << "camera-calibrate: failed to write " << quality_path << ": "
              << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  bool reproj_written = false;
  auto reproj = ocv::compute_camera_reprojection_report_opencv(req.value(), result);
  if (!reproj.ok()) {
    std::cerr << "camera-calibrate: " << reproj.error().message() << "\n";
  } else if (auto s = ci::save_camera_reprojection_report_to_file(reproj.value(),
                                                                  reproj_path);
             !s.ok()) {
    std::cerr << "camera-calibrate: failed to write " << reproj_path << ": "
              << s.message() << "\n";
  } else {
    reproj_written = true;
  }

  ArtifactIndex artifacts;
  artifacts.out_dir = out_dir;
  artifacts.named["result"]  = "result.yaml";
  artifacts.named["quality"] = "quality.yaml";
  if (reproj_written) {
    artifacts.named["reprojection_report"] = "reprojection_report.yaml";
  }
  if (auto s = io::save_artifact_index_to_file(artifacts, art_path); !s.ok()) {
    std::cerr << "camera-calibrate: failed to write " << art_path << ": "
              << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  if (!reproj.ok()) {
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
  std::cout << "  artifacts           : " << art_path << "\n";

  if (!ci::camera_calibration_quality_passed(quality)) {
    std::cerr << "camera-calibrate: quality gate failed (profile="
              << quality.profile << ").\n";
    for (const auto& r : quality.rejection_reasons) {
      std::cerr << "  " << r << "\n";
    }
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  return static_cast<int>(ExitCode::Ok);
}

}  // namespace mscal::cli

// detect-targets-debug — image_folder → opencv_checkerboard (M3h).

#include "detect_targets_debug.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp>
#include <mscal/adapters/euroc_camera/euroc_camera_reader.hpp>
#include <mscal/adapters/common/camera_adapter_registry.hpp>
#include <mscal/adapters/common/camera_data_source_config.hpp>
#include <mscal/adapters/common/camera_dataset_reader.hpp>
#include <mscal/backend/opencv_detectors/checkerboard_detector.hpp>
#include <mscal/backend/target_detection/target_detection_request.hpp>
#include <mscal/backend/target_detection/target_detector_registry.hpp>
#include <mscal/backend/target_detection/target_observation_yaml.hpp>
#include <mscal/core/error_codes.hpp>
#include <mscal/core/status.hpp>
#include <mscal/io/yaml_io.hpp>
#include <mscal/reports/artifact_index.hpp>
#include <mscal/sensors/sensor_id.hpp>
#include <mscal/targets/target_config.hpp>
#include <mscal/targets/target_type.hpp>

namespace mscal::cli {
namespace {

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
    case ErrorCode::ParseError:                  return ExitCode::DatasetError;
    case ErrorCode::QualityGateFailure:          return ExitCode::QualityGateFailure;
    case ErrorCode::BackendUnavailable:
    case ErrorCode::TargetDetectorUnavailable:
    case ErrorCode::CapabilityMissing:
    case ErrorCode::AprilgridDetectorUnavailable: return ExitCode::BackendUnavailable;
    default:                                     return ExitCode::Internal;
  }
}

adapters::common::CameraAdapterRegistry make_camera_registry() {
  adapters::common::CameraAdapterRegistry registry;
  adapters::euroc_camera::register_euroc_camera_adapter(registry);
  adapters::camera_image_folder::register_camera_image_folder_adapter(registry);
  return registry;
}

backend::target_detection::TargetDetectorRegistry make_detector_registry() {
  backend::target_detection::TargetDetectorRegistry registry;
  backend::opencv_detectors::register_opencv_checkerboard_detector(registry);
  return registry;
}

bool validate_image_format(
    const std::string&                           image_format,
    const adapters::common::CameraAdapterRegistry& registry,
    std::string&                                 err) {
  const std::string fmt =
      image_format.empty() ? std::string{"auto"} : image_format;
  if (fmt == "auto") return true;
  if (registry.has_adapter(fmt)) return true;
  err = "detect-targets-debug: unsupported --image-format '" + image_format +
        "'. Supported formats: ";
  const auto fmts = registry.supported_formats();
  for (std::size_t i = 0; i < fmts.size(); ++i) {
    if (i) err += ", ";
    err += fmts[i];
  }
  err += ".";
  return false;
}

std::string yaml_quote(const std::string& s) {
  bool needs = s.empty();
  for (char c : s) {
    if (c == '"' || c == '\n' || c == ':' || c == '#') needs = true;
  }
  if (!needs) return s;
  std::ostringstream oss;
  oss << '"';
  for (char c : s) {
    if (c == '"') oss << "\\\"";
    else if (c == '\n') oss << "\\n";
    else oss << c;
  }
  oss << '"';
  return oss.str();
}

void write_yaml_sequence(std::ostream& out, const char* key,
                         const std::vector<std::string>& items) {
  out << key << ":\n";
  if (items.empty()) {
    out << "  []\n";
    return;
  }
  for (const auto& item : items) {
    out << "  - " << yaml_quote(item) << "\n";
  }
}

Status write_target_detection_summary(
    const std::string& path,
    const backend::target_detection::TargetDetectionResult& result,
    const std::string& input_path,
    const std::string& image_format,
    int checkerboard_rows,
    int checkerboard_cols,
    double square_size_m) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path);
  }

  std::size_t observation_count = 0;
  for (const auto& obs : result.observations) {
    if (!obs.empty()) ++observation_count;
  }

  out << "schema: mscal.target_detection_debug.v1\n";
  out << "run_id: \"\"\n";
  out << "sensor_id: " << yaml_quote(result.sensor_id.to_string()) << "\n";
  out << "input_path: " << yaml_quote(input_path) << "\n";
  out << "image_format: " << yaml_quote(image_format) << "\n";
  out << "detector_name: " << yaml_quote(result.detector_name) << "\n";
  out << "target_type: " << yaml_quote(std::string{target_type_name(result.target_type)})
      << "\n";
  out << "checkerboard_rows: " << checkerboard_rows << "\n";
  out << "checkerboard_cols: " << checkerboard_cols << "\n";
  out << "square_size: " << std::setprecision(17) << square_size_m << "\n";
  out << "frame_count: " << result.frame_count << "\n";
  out << "processed_frame_count: " << result.processed_frame_count << "\n";
  out << "successful_frame_count: " << result.successful_frame_count << "\n";
  out << "failed_frame_count: " << result.failed_frame_count << "\n";
  out << "observation_count: " << observation_count << "\n";
  write_yaml_sequence(out, "failed_frames", result.failed_frames);
  write_yaml_sequence(out, "warnings", result.warnings);
  write_yaml_sequence(out, "rejection_reasons", result.rejection_reasons);

  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError, "write failed: " + path);
}

}  // namespace

int run_detect_targets_debug(const std::string& images_path,
                             const std::string& image_format,
                             const std::string& sensor_id_str,
                             const std::string& target_name,
                             int                checkerboard_rows,
                             int                checkerboard_cols,
                             double             square_size_m,
                             const std::string& detector_name,
                             const std::string& checkerboard_profile,
                             const std::string& out_dir) {
  namespace fs     = std::filesystem;
  namespace common = adapters::common;
  namespace td     = backend::target_detection;

  if (images_path.empty()) {
    std::cerr << "detect-targets-debug: --images is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (out_dir.empty()) {
    std::cerr << "detect-targets-debug: --out is required.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (target_name != "checkerboard") {
    std::cerr << "detect-targets-debug: unsupported --target '" << target_name
              << "'. Only checkerboard is available in this wave.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (checkerboard_rows < 2 || checkerboard_cols < 2) {
    std::cerr << "detect-targets-debug: --checkerboard-rows and "
                 "--checkerboard-cols must each be >= 2 (inner-corner counts).\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (square_size_m <= 0.0) {
    std::cerr << "detect-targets-debug: --square-size must be > 0.\n";
    return static_cast<int>(ExitCode::UserError);
  }
  if (!checkerboard_profile.empty() && checkerboard_profile != "default" &&
      checkerboard_profile != "robust") {
    std::cerr << "detect-targets-debug: unsupported --checkerboard-profile '"
              << checkerboard_profile << "' (expected default or robust).\n";
    return static_cast<int>(ExitCode::UserError);
  }

  const std::string det_name =
      detector_name.empty() ? std::string{"opencv_checkerboard"} : detector_name;

  CheckerboardConfig board_cfg{checkerboard_rows, checkerboard_cols, square_size_m};
  if (auto v = board_cfg.validate(); !v.ok()) {
    std::cerr << "detect-targets-debug: " << v.message() << "\n";
    return static_cast<int>(exit_code_for(v.code()));
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (ec) {
    std::cerr << "detect-targets-debug: cannot create --out '" << out_dir
              << "': " << ec.message() << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto camera_reg = make_camera_registry();
  std::string err;
  if (!validate_image_format(image_format, camera_reg, err)) {
    std::cerr << err << "\n";
    return static_cast<int>(ExitCode::UserError);
  }

  common::CameraDataSourceConfig cam_cfg;
  cam_cfg.input_path       = images_path;
  cam_cfg.sensor_id        = sensor_id_str;
  cam_cfg.requested_format = image_format.empty() ? std::string{"auto"} : image_format;

  auto loaded = common::load_camera_dataset(camera_reg, cam_cfg);
  if (!loaded.ok()) {
    std::cerr << "detect-targets-debug: " << loaded.error().message() << "\n";
    return static_cast<int>(exit_code_for(loaded.error().code()));
  }

  const auto& dataset = loaded.value();
  if (dataset.frames.empty()) {
    std::cerr << "detect-targets-debug: no image frames in '" << images_path
              << "'.\n";
    return static_cast<int>(ExitCode::DatasetError);
  }

  const std::string detected_format = dataset.metadata.detected_format;

  auto detector_reg = make_detector_registry();
  if (!detector_reg.has_detector(det_name)) {
    std::cerr << "detect-targets-debug: unsupported --detector '" << det_name
              << "'.\n";
    return static_cast<int>(ExitCode::UserError);
  }

  auto detector = detector_reg.resolve_detector(det_name);
  if (!detector.ok()) {
    std::cerr << "detect-targets-debug: " << detector.error().message() << "\n";
    return static_cast<int>(exit_code_for(detector.error().code()));
  }

  td::TargetDetectionRequest req;
  req.sensor_id  = SensorId{SensorKind::Camera, sensor_id_str};
  req.target     = board_cfg;
  req.frames     = dataset.frames;
  req.input_path = images_path;
  if (!checkerboard_profile.empty()) {
    req.options["checkerboard_profile"] = checkerboard_profile;
  }

  auto detected = detector.value()->detect(req);
  if (!detected.ok()) {
    std::cerr << "detect-targets-debug: " << detected.error().message() << "\n";
    return static_cast<int>(exit_code_for(detected.error().code()));
  }

  const auto& result = detected.value();

  const auto summary_path =
      (fs::path{out_dir} / "target_detection_summary.yaml").string();
  if (auto s = write_target_detection_summary(
          summary_path, result, images_path, detected_format, checkerboard_rows,
          checkerboard_cols, square_size_m);
      !s.ok()) {
    std::cerr << "detect-targets-debug: failed to write " << summary_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  const auto observations_path =
      (fs::path{out_dir} / "target_observations.yaml").string();
  if (auto s = td::save_target_observations_to_file(
          result, dataset.frames, board_cfg, observations_path);
      !s.ok()) {
    std::cerr << "detect-targets-debug: failed to write " << observations_path
              << ": " << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  ArtifactIndex artifacts;
  artifacts.out_dir = out_dir;
  artifacts.named["target_detection_summary"] = "target_detection_summary.yaml";
  artifacts.named["target_observations"]      = "target_observations.yaml";
  const auto art_path = (fs::path{out_dir} / "artifacts.yaml").string();
  if (auto s = io::save_artifact_index_to_file(artifacts, art_path); !s.ok()) {
    std::cerr << "detect-targets-debug: failed to write " << art_path << ": "
              << s.message() << "\n";
    return static_cast<int>(exit_code_for(s.code()));
  }

  std::size_t observation_count = 0;
  for (const auto& obs : result.observations) {
    if (!obs.empty()) ++observation_count;
  }

  std::cout << "detect-targets-debug\n"
            << "  input            : " << images_path << "\n"
            << "  sensor           : " << result.sensor_id.to_string() << "\n"
            << "  target           : checkerboard\n"
            << "  detector         : " << result.detector_name << "\n"
            << "  checkerboard_profile : " << checkerboard_profile << "\n"
            << "  frames           : " << result.frame_count << "\n"
            << "  successful       : " << result.successful_frame_count << "\n"
            << "  failed           : " << result.failed_frame_count << "\n"
            << "  observations     : " << observation_count << "\n"
            << "  observations_yaml: " << observations_path << "\n"
            << "  out_dir          : " << out_dir << "\n";

  if (result.successful_frame_count == 0 && result.frame_count > 0) {
    std::cerr << "detect-targets-debug: no frames detected successfully.\n";
    return static_cast<int>(ExitCode::QualityGateFailure);
  }

  return static_cast<int>(ExitCode::Ok);
}

}  // namespace mscal::cli

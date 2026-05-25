// artifact_bundle_loader.cpp — GUI-side artifact bundle loader (M5g).

#include "workbench/artifact_bundle_loader.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

const char* kCameraFiles[] = {
    "artifacts.yaml",
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
};

const char* kImuFiles[] = {
    "artifacts.yaml",
    "result.yaml",
    "quality.yaml",
    "diagnostics.yaml",
    "allan_curve.csv",
    "allan_noise_summary.csv",
};

std::filesystem::path resolve_directory(
    const std::filesystem::path& directory) {
  std::error_code ec;
  auto resolved = std::filesystem::weakly_canonical(directory, ec);
  if (ec) {
    resolved = std::filesystem::absolute(directory, ec);
  }
  return resolved;
}

ArtifactBundleType detect_type(const std::filesystem::path& dir) {
  if (std::filesystem::is_regular_file(dir / "reprojection_report.yaml")) {
    return ArtifactBundleType::CameraCalibrate;
  }
  if (std::filesystem::is_regular_file(dir / "allan_curve.csv") &&
      std::filesystem::is_regular_file(dir / "allan_noise_summary.csv")) {
    return ArtifactBundleType::ImuCalibrate;
  }

  const auto arts = dir / "artifacts.yaml";
  if (std::filesystem::is_regular_file(arts)) {
    try {
      const YAML::Node root = YAML::LoadFile(arts.string());
      const YAML::Node named = root["named"];
      if (named && named.IsMap()) {
        if (named["reprojection_report"]) {
          return ArtifactBundleType::CameraCalibrate;
        }
        if (named["allan_curve"]) {
          return ArtifactBundleType::ImuCalibrate;
        }
      }
    } catch (const YAML::Exception&) {
      // fall through
    }
  }
  return ArtifactBundleType::Unknown;
}

std::vector<ArtifactFileStatus> collect_files(
    const std::filesystem::path& dir, ArtifactBundleType type) {
  const char* const* names =
      (type == ArtifactBundleType::ImuCalibrate) ? kImuFiles : kCameraFiles;
  const std::size_t count =
      (type == ArtifactBundleType::ImuCalibrate)
          ? (sizeof(kImuFiles) / sizeof(kImuFiles[0]))
          : (sizeof(kCameraFiles) / sizeof(kCameraFiles[0]));

  std::vector<ArtifactFileStatus> out;
  out.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    ArtifactFileStatus st;
    st.name   = names[i];
    st.path   = dir / st.name;
    st.exists = std::filesystem::is_regular_file(st.path);
    out.push_back(std::move(st));
  }
  return out;
}

std::optional<YAML::Node> load_yaml_file(const std::filesystem::path& path,
                                         LoadedArtifactBundle* bundle) {
  if (!std::filesystem::is_regular_file(path)) {
    bundle->errors.push_back("missing file: " + path.filename().string());
    return std::nullopt;
  }
  try {
    return YAML::LoadFile(path.string());
  } catch (const YAML::Exception& ex) {
    bundle->errors.push_back(path.filename().string() + ": " + ex.what());
    return std::nullopt;
  }
}

std::string yaml_string(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return {};
  }
  return v.as<std::string>();
}

std::optional<double> yaml_double(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    const double d = v.as<double>();
    if (!std::isfinite(d)) {
      return std::nullopt;
    }
    return d;
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<std::size_t> yaml_size(const YAML::Node& n, const char* key) {
  const auto d = yaml_double(n, key);
  if (!d || *d < 0.0) {
    return std::nullopt;
  }
  return static_cast<std::size_t>(*d);
}

std::string format_sensor_id(const YAML::Node& result) {
  const std::string direct = yaml_string(result, "sensor_id");
  if (!direct.empty()) {
    return direct;
  }
  const YAML::Node sensor = result["sensor"];
  if (!sensor || !sensor.IsMap()) {
    return {};
  }
  const std::string kind = yaml_string(sensor, "kind");
  const std::string id   = yaml_string(sensor, "id");
  if (!id.empty() && !kind.empty()) {
    return kind + ":" + id;
  }
  return id;
}

std::size_t count_csv_data_rows(const std::filesystem::path& path,
                                LoadedArtifactBundle* bundle) {
  if (!std::filesystem::is_regular_file(path)) {
    bundle->errors.push_back("missing file: " + path.filename().string());
    return 0;
  }
  std::ifstream in(path);
  if (!in) {
    bundle->warnings.push_back("cannot read: " + path.filename().string());
    return 0;
  }
  std::size_t lines = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty()) {
      ++lines;
    }
  }
  return lines > 0 ? lines - 1 : 0;
}

void parse_camera_summary(const std::filesystem::path& dir,
                          LoadedArtifactBundle* bundle) {
  CameraArtifactSummary summary;

  if (const auto result = load_yaml_file(dir / "result.yaml", bundle)) {
    summary.sensor_id = format_sensor_id(*result);
    if (const YAML::Node intr = (*result)["intrinsics"]) {
      if (const auto v = yaml_double(intr, "fx")) {
        summary.fx     = *v;
        summary.has_fx = true;
      }
      if (const auto v = yaml_double(intr, "fy")) {
        summary.fy     = *v;
        summary.has_fy = true;
      }
      if (const auto v = yaml_double(intr, "cx")) {
        summary.cx     = *v;
        summary.has_cx = true;
      }
      if (const auto v = yaml_double(intr, "cy")) {
        summary.cy     = *v;
        summary.has_cy = true;
      }
    }
    if (const auto v = yaml_double(*result, "rms_reprojection_error")) {
      summary.rms_reprojection_error = *v;
      summary.has_rms                = true;
    }
    if (const auto v = yaml_size(*result, "view_count")) {
      summary.view_count     = *v;
      summary.has_view_count = true;
    }
    if (const auto v = yaml_size(*result, "observation_count")) {
      summary.observation_count     = *v;
      summary.has_observation_count = true;
    }
  }

  if (const auto quality = load_yaml_file(dir / "quality.yaml", bundle)) {
    summary.status = yaml_string(*quality, "status");
  }

  if (const auto reproj =
          load_yaml_file(dir / "reprojection_report.yaml", bundle)) {
    if (const auto v = yaml_double(*reproj, "rmse_px")) {
      summary.reprojection_rmse_px = *v;
      summary.has_reproj_rmse      = true;
    }
    if (const auto v = yaml_double(*reproj, "max_error_px")) {
      summary.reprojection_max_error_px = *v;
      summary.has_reproj_max            = true;
    }
    if (const auto v = yaml_size(*reproj, "view_count")) {
      summary.view_count     = *v;
      summary.has_view_count = true;
    }
    if (const auto v = yaml_size(*reproj, "observation_count")) {
      summary.observation_count     = *v;
      summary.has_observation_count = true;
    }
  }

  bundle->camera = summary;
}

void parse_imu_summary(const std::filesystem::path& dir,
                       LoadedArtifactBundle* bundle) {
  ImuArtifactSummary summary;

  if (const auto result = load_yaml_file(dir / "result.yaml", bundle)) {
    summary.sensor_id = format_sensor_id(*result);
    if (const auto v = yaml_size(*result, "sample_count")) {
      summary.sample_count     = *v;
      summary.has_sample_count = true;
    }
    if (const auto v = yaml_double(*result, "duration_s")) {
      summary.duration_s     = *v;
      summary.has_duration_s = true;
    }
    if (const auto v = yaml_double(*result, "sample_rate_hz")) {
      summary.sample_rate_hz     = *v;
      summary.has_sample_rate_hz = true;
    }
  }

  if (const auto quality = load_yaml_file(dir / "quality.yaml", bundle)) {
    summary.status = yaml_string(*quality, "status");
  }

  if (const auto diag = load_yaml_file(dir / "diagnostics.yaml", bundle)) {
    const YAML::Node imu = (*diag)["imu"];
    const YAML::Node src = imu && imu.IsMap() ? imu : *diag;
    if (const auto v = yaml_size(src, "sample_count")) {
      summary.sample_count     = *v;
      summary.has_sample_count = true;
    }
    if (const auto v = yaml_double(src, "duration_s")) {
      summary.duration_s     = *v;
      summary.has_duration_s = true;
    }
    if (const auto v = yaml_double(src, "sample_rate_hz")) {
      summary.sample_rate_hz     = *v;
      summary.has_sample_rate_hz = true;
    }
  }

  summary.allan_curve_rows =
      count_csv_data_rows(dir / "allan_curve.csv", bundle);
  summary.allan_noise_summary_rows =
      count_csv_data_rows(dir / "allan_noise_summary.csv", bundle);

  bundle->imu = summary;
}

void validate_required_files(LoadedArtifactBundle* bundle) {
  for (const auto& f : bundle->files) {
    if (!f.exists) {
      bundle->errors.push_back("missing required file: " + f.name);
    }
  }
}

}  // namespace

const char* artifact_bundle_type_name(ArtifactBundleType type) {
  switch (type) {
    case ArtifactBundleType::CameraCalibrate:
      return "camera-calibrate";
    case ArtifactBundleType::ImuCalibrate:
      return "imu-calibrate";
    default:
      return "unknown";
  }
}

bool bundle_load_ok(const LoadedArtifactBundle& bundle) {
  return bundle.errors.empty() && bundle.type != ArtifactBundleType::Unknown;
}

LoadedArtifactBundle load_artifact_bundle_summary(
    const std::filesystem::path& directory) {
  LoadedArtifactBundle bundle;
  bundle.directory = resolve_directory(directory);

  if (!std::filesystem::exists(bundle.directory)) {
    bundle.errors.push_back("directory does not exist: " +
                            bundle.directory.string());
    return bundle;
  }
  if (!std::filesystem::is_directory(bundle.directory)) {
    bundle.errors.push_back("not a directory: " + bundle.directory.string());
    return bundle;
  }

  bundle.type  = detect_type(bundle.directory);
  bundle.files = collect_files(bundle.directory, bundle.type);

  if (bundle.type == ArtifactBundleType::Unknown) {
    bundle.errors.push_back(
        "cannot detect bundle type (expected camera reprojection_report.yaml "
        "or IMU allan_curve.csv + allan_noise_summary.csv)");
    return bundle;
  }

  validate_required_files(&bundle);
  if (!bundle.errors.empty()) {
    return bundle;
  }

  if (bundle.type == ArtifactBundleType::CameraCalibrate) {
    parse_camera_summary(bundle.directory, &bundle);
  } else {
    parse_imu_summary(bundle.directory, &bundle);
  }

  return bundle;
}

}  // namespace mscal::gui::workbench

// artifact_bundle_loader.cpp — GUI-side artifact bundle loader (M5g/M5h).

#include "workbench/artifact_bundle_loader.hpp"

#include <cstdint>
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

std::optional<bool> yaml_bool(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<bool>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::optional<int64_t> yaml_int64(const YAML::Node& n, const char* key) {
  const YAML::Node v = n[key];
  if (!v || !v.IsScalar()) {
    return std::nullopt;
  }
  try {
    return v.as<int64_t>();
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }
}

std::vector<std::string> yaml_string_list(const YAML::Node& n,
                                          const char* key) {
  std::vector<std::string> out;
  const YAML::Node v = n[key];
  if (!v || !v.IsSequence()) {
    return out;
  }
  for (const auto& item : v) {
    if (item.IsScalar()) {
      out.push_back(item.as<std::string>());
    }
  }
  return out;
}

void yaml_distortion_coefficients(const YAML::Node& result,
                                  CameraArtifactSummary* summary) {
  const YAML::Node dist = result["distortion"];
  if (!dist || !dist.IsMap()) {
    return;
  }
  const YAML::Node coeffs = dist["coefficients"];
  if (!coeffs || !coeffs.IsSequence()) {
    return;
  }
  for (const auto& c : coeffs) {
    if (c.IsScalar()) {
      try {
        summary->distortion_coefficients.push_back(c.as<double>());
      } catch (const YAML::Exception&) {
        // skip invalid entry
      }
    }
  }
}

void yaml_image_size(const YAML::Node& result, CameraArtifactSummary* summary) {
  const YAML::Node size = result["image_size"];
  if (size && size.IsMap()) {
    if (const auto w = yaml_size(size, "width")) {
      summary->image_width     = *w;
      summary->has_image_width = true;
    }
    if (const auto h = yaml_size(size, "height")) {
      summary->image_height     = *h;
      summary->has_image_height = true;
    }
    return;
  }
  if (const auto w = yaml_size(result, "image_width")) {
    summary->image_width     = *w;
    summary->has_image_width = true;
  }
  if (const auto h = yaml_size(result, "image_height")) {
    summary->image_height     = *h;
    summary->has_image_height = true;
  }
}

void yaml_checks_map(const YAML::Node& quality, CameraArtifactSummary* summary) {
  const YAML::Node checks = quality["checks"];
  if (!checks || !checks.IsMap()) {
    return;
  }
  for (auto it = checks.begin(); it != checks.end(); ++it) {
    const std::string key = it->first.as<std::string>();
    if (it->second.IsScalar()) {
      try {
        summary->checks[key] = it->second.as<bool>();
      } catch (const YAML::Exception&) {
        // skip
      }
    }
  }
}

void yaml_reprojection_metrics_block(const YAML::Node& metrics,
                                     CameraArtifactSummary* summary) {
  if (!metrics || !metrics.IsMap()) {
    return;
  }
  if (const auto v = yaml_double(metrics, "reprojection_rmse_px")) {
    summary->reprojection_rmse_px = *v;
    summary->has_reproj_rmse      = true;
  }
  if (const auto v = yaml_double(metrics, "reprojection_mean_error_px")) {
    summary->reprojection_mean_error_px = *v;
    summary->has_reproj_mean            = true;
  }
  if (const auto v = yaml_double(metrics, "reprojection_median_error_px")) {
    summary->reprojection_median_error_px = *v;
    summary->has_reproj_median            = true;
  }
  if (const auto v = yaml_double(metrics, "reprojection_max_error_px")) {
    summary->reprojection_max_error_px = *v;
    summary->has_reproj_max              = true;
  }
  if (const auto v = yaml_double(metrics, "worst_view_rmse_px")) {
    summary->worst_view_rmse_px     = *v;
    summary->has_worst_view_rmse    = true;
  }
  if (const auto v = yaml_double(metrics, "worst_view_max_error_px")) {
    summary->worst_view_max_error_px = *v;
    summary->has_worst_view_max      = true;
  }
  if (const auto v = yaml_size(metrics, "views_over_max_error_threshold")) {
    summary->views_over_max_error_threshold = *v;
    summary->has_views_over_max             = true;
  }
  if (const auto v = yaml_size(metrics, "views_over_rmse_threshold")) {
    summary->views_over_rmse_threshold = *v;
    summary->has_views_over_rmse       = true;
  }
}

void parse_reprojection_views(const YAML::Node& reproj,
                              CameraArtifactSummary* summary) {
  const YAML::Node views = reproj["views"];
  if (!views || !views.IsSequence()) {
    return;
  }
  summary->views.reserve(views.size());
  for (const auto& item : views) {
    if (!item.IsMap()) {
      continue;
    }
    CameraReprojectionViewSummary v;
    if (const auto idx = yaml_size(item, "view_index")) {
      v.view_index = *idx;
    }
    v.frame_path = yaml_string(item, "frame_path");
    v.timestamp_ns = yaml_int64(item, "timestamp_ns");
    if (const auto ok = yaml_bool(item, "pose_ok")) {
      v.pose_ok     = *ok;
      v.has_pose_ok = true;
    }
    if (const auto pc = yaml_size(item, "point_count")) {
      v.point_count     = *pc;
      v.has_point_count = true;
    }
    if (const auto r = yaml_double(item, "rmse_px")) {
      v.rmse_px     = *r;
      v.has_rmse_px = true;
    }
    if (const auto m = yaml_double(item, "mean_error_px")) {
      v.mean_error_px     = *m;
      v.has_mean_error_px = true;
    }
    if (const auto mx = yaml_double(item, "max_error_px")) {
      v.max_error_px     = *mx;
      v.has_max_error_px = true;
    }
    v.warnings = yaml_string_list(item, "warnings");
    summary->views.push_back(std::move(v));
  }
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
    summary.schema     = yaml_string(*result, "schema");
    summary.sensor_id  = format_sensor_id(*result);
    summary.solver_name  = yaml_string(*result, "solver_name");
    summary.camera_model = yaml_string(*result, "camera_model");
    yaml_image_size(*result, &summary);
    yaml_distortion_coefficients(*result, &summary);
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
    summary.profile = yaml_string(*quality, "profile");
    if (summary.solver_name.empty()) {
      summary.solver_name = yaml_string(*quality, "solver_name");
    }
    if (summary.camera_model.empty()) {
      summary.camera_model = yaml_string(*quality, "camera_model");
    }
    if (!summary.has_image_width || !summary.has_image_height) {
      const YAML::Node input = (*quality)["input_metrics"];
      if (input && input.IsMap()) {
        yaml_image_size(input, &summary);
      }
    }
    summary.warnings = yaml_string_list(*quality, "warnings");
    summary.rejection_reasons =
        yaml_string_list(*quality, "rejection_reasons");
    yaml_checks_map(*quality, &summary);
    yaml_reprojection_metrics_block((*quality)["reprojection_metrics"],
                                    &summary);
  }

  if (const auto reproj =
          load_yaml_file(dir / "reprojection_report.yaml", bundle)) {
    if (const auto v = yaml_double(*reproj, "rmse_px")) {
      summary.report_rmse_px = *v;
      summary.has_report_rmse = true;
      if (!summary.has_reproj_rmse) {
        summary.reprojection_rmse_px = *v;
        summary.has_reproj_rmse      = true;
      }
    }
    if (const auto v = yaml_double(*reproj, "mean_error_px")) {
      summary.report_mean_error_px = *v;
      summary.has_report_mean      = true;
      if (!summary.has_reproj_mean) {
        summary.reprojection_mean_error_px = *v;
        summary.has_reproj_mean            = true;
      }
    }
    if (const auto v = yaml_double(*reproj, "median_error_px")) {
      summary.report_median_error_px = *v;
      summary.has_report_median      = true;
      if (!summary.has_reproj_median) {
        summary.reprojection_median_error_px = *v;
        summary.has_reproj_median            = true;
      }
    }
    if (const auto v = yaml_double(*reproj, "max_error_px")) {
      summary.report_max_error_px = *v;
      summary.has_report_max      = true;
      if (!summary.has_reproj_max) {
        summary.reprojection_max_error_px = *v;
        summary.has_reproj_max            = true;
      }
    }
    if (const auto v = yaml_size(*reproj, "view_count")) {
      summary.view_count     = *v;
      summary.has_view_count = true;
    }
    if (const auto v = yaml_size(*reproj, "observation_count")) {
      summary.observation_count     = *v;
      summary.has_observation_count = true;
    }
    if (const auto v = yaml_size(*reproj, "total_point_count")) {
      summary.report_total_point_count = *v;
      summary.has_report_total_points  = true;
    }
    parse_reprojection_views(*reproj, &summary);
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

// artifact_bundle_loader.cpp — GUI-side artifact bundle loader (M5g–M5i).

#include "workbench/artifact_bundle_loader.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

namespace mscal::gui::workbench {
namespace {

const char* kCameraRequiredFiles[] = {
    "artifacts.yaml",
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
};

const char* kCameraOptionalFiles[] = {
    "reprojection_residuals.yaml",
    "calibration_report.md",
    "view_quality.csv",
    "quality_summary.yaml",
    "dataset_view_quality.csv",
    "dataset_quality_summary.yaml",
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

void append_file_status(std::vector<ArtifactFileStatus>* out,
                        const std::filesystem::path& dir, const char* name,
                        bool optional) {
  ArtifactFileStatus st;
  st.name     = name;
  st.path     = dir / st.name;
  st.exists   = std::filesystem::is_regular_file(st.path);
  st.optional = optional;
  out->push_back(std::move(st));
}

std::vector<ArtifactFileStatus> collect_files(
    const std::filesystem::path& dir, ArtifactBundleType type) {
  std::vector<ArtifactFileStatus> out;
  if (type == ArtifactBundleType::ImuCalibrate) {
    const std::size_t count = sizeof(kImuFiles) / sizeof(kImuFiles[0]);
    out.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      append_file_status(&out, dir, kImuFiles[i], false);
    }
    return out;
  }

  const std::size_t req_count =
      sizeof(kCameraRequiredFiles) / sizeof(kCameraRequiredFiles[0]);
  const std::size_t opt_count =
      sizeof(kCameraOptionalFiles) / sizeof(kCameraOptionalFiles[0]);
  out.reserve(req_count + opt_count);
  for (std::size_t i = 0; i < req_count; ++i) {
    append_file_status(&out, dir, kCameraRequiredFiles[i], false);
  }
  for (std::size_t i = 0; i < opt_count; ++i) {
    append_file_status(&out, dir, kCameraOptionalFiles[i], true);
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

std::optional<int> yaml_int(const YAML::Node& n, const char* key);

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

void parse_quality_summary(const YAML::Node& node, CameraArtifactSummary* summary) {
  if (!node || !node.IsMap()) {
    return;
  }
  CameraQualitySummary qs;
  qs.view_count             = yaml_int(node, "view_count");
  qs.correspondence_count   = yaml_int(node, "correspondence_count");
  qs.rms_reprojection_error_px  = yaml_double(node, "rms_reprojection_error_px");
  qs.max_reprojection_error_px  = yaml_double(node, "max_reprojection_error_px");
  qs.mean_reprojection_error_px = yaml_double(node, "mean_reprojection_error_px");
  qs.median_reprojection_error_px = yaml_double(node, "median_reprojection_error_px");
  qs.severe_residual_count  = yaml_int(node, "severe_residual_count");
  qs.severe_residual_fraction = yaml_double(node, "severe_residual_fraction");
  qs.decision_summary       = yaml_string(node, "decision_summary");
  summary->quality_summary_data = std::move(qs);
}

void parse_gate_results(const YAML::Node& node, CameraArtifactSummary* summary) {
  if (!node || !node.IsSequence()) {
    return;
  }
  for (std::size_t i = 0; i < node.size(); ++i) {
    const YAML::Node& entry = node[static_cast<int>(i)];
    if (!entry || !entry.IsMap()) {
      continue;
    }
    CameraQualityGateResult gate;
    gate.name               = yaml_string(entry, "name");
    gate.decision           = yaml_string(entry, "decision");
    gate.value              = yaml_double(entry, "value");
    gate.warning_threshold  = yaml_double(entry, "warning_threshold");
    gate.failure_threshold  = yaml_double(entry, "failure_threshold");
    gate.reason             = yaml_string(entry, "reason");
    summary->gate_results.push_back(std::move(gate));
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

// quality_summary.yaml is an M7a optional artifact; older bundles simply do
// not have it and keep quality_diagnostics.available == false.
void parse_quality_diagnostics(const std::filesystem::path& dir,
                               LoadedArtifactBundle* bundle,
                               CameraArtifactSummary* summary) {
  const auto path = dir / "quality_summary.yaml";
  if (!std::filesystem::is_regular_file(path)) {
    return;
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const YAML::Exception& ex) {
    bundle->warnings.push_back(path.filename().string() + ": " + ex.what());
    return;
  }
  if (!root.IsMap()) {
    bundle->warnings.push_back("quality_summary.yaml: root must be a map");
    return;
  }

  CameraQualityDiagnosticsSummary diag;
  diag.available = true;
  diag.schema    = yaml_string(root, "schema");
  diag.view_count              = yaml_int(root, "view_count");
  diag.total_observation_count = yaml_int(root, "total_observation_count");
  diag.overall_rmse_px     = yaml_double(root, "overall_rmse_px");
  diag.median_view_rmse_px = yaml_double(root, "median_view_rmse_px");
  diag.p95_view_rmse_px    = yaml_double(root, "p95_view_rmse_px");
  diag.max_view_rmse_px    = yaml_double(root, "max_view_rmse_px");

  const YAML::Node outliers = root["outlier_candidates"];
  if (outliers && outliers.IsMap()) {
    diag.outlier_method          = yaml_string(outliers, "method");
    diag.outlier_description     = yaml_string(outliers, "description");
    diag.outlier_threshold_px    = yaml_double(outliers, "threshold_px");
    diag.outlier_candidate_count = yaml_int(outliers, "candidate_count");
  }

  const YAML::Node worst = root["worst_views"];
  if (worst && worst.IsSequence()) {
    for (const auto& item : worst) {
      if (!item.IsMap()) {
        continue;
      }
      CameraQualityDiagnosticsView v;
      v.worst_rank        = yaml_int(item, "worst_rank");
      v.view_index        = yaml_int(item, "view_index");
      v.frame_path        = yaml_string(item, "frame_path");
      v.point_count       = yaml_int(item, "point_count");
      v.rmse_px           = yaml_double(item, "rmse_px");
      v.mean_error_px     = yaml_double(item, "mean_error_px");
      v.max_error_px      = yaml_double(item, "max_error_px");
      v.outlier_candidate = yaml_bool(item, "outlier_candidate");
      diag.worst_views.push_back(std::move(v));
    }
  }

  summary->quality_diagnostics = std::move(diag);
}

// dataset_quality_summary.yaml is an M7b optional advisory artifact; older
// bundles simply do not have it and keep dataset_preflight.available == false.
void parse_dataset_preflight(const std::filesystem::path& dir,
                             LoadedArtifactBundle* bundle,
                             CameraArtifactSummary* summary) {
  const auto path = dir / "dataset_quality_summary.yaml";
  if (!std::filesystem::is_regular_file(path)) {
    return;
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(path.string());
  } catch (const YAML::Exception& ex) {
    bundle->warnings.push_back(path.filename().string() + ": " + ex.what());
    return;
  }
  if (!root.IsMap()) {
    bundle->warnings.push_back("dataset_quality_summary.yaml: root must be a map");
    return;
  }

  CameraDatasetPreflightSummary pre;
  pre.available = true;
  pre.schema    = yaml_string(root, "schema");
  pre.total_input_frame_count = yaml_int(root, "total_input_frame_count");
  pre.detected_view_count     = yaml_int(root, "detected_view_count");
  pre.detection_ratio         = yaml_double(root, "detection_ratio");
  pre.total_observation_count = yaml_int(root, "total_observation_count");
  pre.geometry_available      = yaml_bool(root, "geometry_available");

  const YAML::Node coverage = root["coverage"];
  if (coverage && coverage.IsMap()) {
    pre.covered_cell_count   = yaml_int(coverage, "covered_cell_count");
    pre.center_covered       = yaml_bool(coverage, "center_covered");
    pre.corner_covered_count = yaml_int(coverage, "corner_covered_count");
  }
  const YAML::Node scale = root["scale_distribution"];
  if (scale && scale.IsMap()) {
    pre.scale_bin_count = yaml_int(scale, "occupied_log2_bins");
  }
  const YAML::Node orientation = root["orientation_diversity"];
  if (orientation && orientation.IsMap()) {
    pre.orientation_bin_count = yaml_int(orientation, "occupied_30deg_bins");
  }
  const YAML::Node redundancy = root["redundancy"];
  if (redundancy && redundancy.IsMap()) {
    pre.redundancy_candidate_count = yaml_int(redundancy, "candidate_count");
  }
  pre.findings = yaml_string_list(root, "findings");
  const YAML::Node readiness = root["readiness"];
  if (readiness && readiness.IsMap()) {
    pre.readiness = yaml_string(readiness, "classification");
  } else {
    pre.readiness = yaml_string(root, "readiness");
  }

  summary->dataset_preflight = std::move(pre);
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

std::string trim_copy(std::string s) {
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  s.erase(s.begin(),
          std::find_if(s.begin(), s.end(), not_space));
  s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
  return s;
}

std::vector<std::string> split_csv_line(const std::string& line) {
  std::vector<std::string> out;
  std::string cell;
  std::istringstream ss(line);
  while (std::getline(ss, cell, ',')) {
    out.push_back(trim_copy(cell));
  }
  return out;
}

bool csv_cell_is_nan(const std::string& cell) {
  if (cell.empty()) {
    return true;
  }
  const std::string lower = [&]() {
    std::string s = cell;
    for (char& c : s) {
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
  }();
  return lower == "nan" || lower == "-nan" || lower == "+nan";
}

bool csv_cell_is_finite_double(const std::string& cell) {
  if (csv_cell_is_nan(cell)) {
    return false;
  }
  try {
    const double v = std::stod(cell);
    return std::isfinite(v);
  } catch (const std::exception&) {
    return false;
  }
}

std::optional<double> csv_cell_as_double(const std::string& cell) {
  if (!csv_cell_is_finite_double(cell)) {
    return std::nullopt;
  }
  try {
    return std::stod(cell);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<ParsedCsvTable> parse_csv_file(const std::filesystem::path& path,
                                             LoadedArtifactBundle* bundle) {
  if (!std::filesystem::is_regular_file(path)) {
    bundle->errors.push_back("missing file: " + path.filename().string());
    return std::nullopt;
  }
  std::ifstream in(path);
  if (!in) {
    bundle->warnings.push_back("cannot read: " + path.filename().string());
    return std::nullopt;
  }
  ParsedCsvTable table;
  std::string line;
  if (!std::getline(in, line)) {
    return table;
  }
  table.columns = split_csv_line(line);
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    table.rows.push_back(split_csv_line(line));
  }
  return table;
}

bool column_name_contains(const std::string& name, const char* needle) {
  return name.find(needle) != std::string::npos;
}

std::optional<std::size_t> find_column_index(
    const std::vector<std::string>& columns, const char* name) {
  for (std::size_t i = 0; i < columns.size(); ++i) {
    if (columns[i] == name) {
      return i;
    }
  }
  return std::nullopt;
}

void summarize_allan_curve_csv(const ParsedCsvTable& table,
                               ImuAllanCurveSummary* summary) {
  summary->allan_curve = table;
  summary->row_count   = table.rows.size();

  const std::size_t preview_n = std::min<std::size_t>(10, table.rows.size());
  summary->preview_rows.columns = table.columns;
  summary->preview_rows.rows.assign(table.rows.begin(),
                                    table.rows.begin() +
                                        static_cast<std::ptrdiff_t>(preview_n));

  std::optional<std::size_t> tau_idx = find_column_index(table.columns, "tau_s");
  if (!tau_idx) {
    tau_idx = find_column_index(table.columns, "tau");
  }

  std::vector<std::size_t> adev_cols;
  for (std::size_t i = 0; i < table.columns.size(); ++i) {
    if (column_name_contains(table.columns[i], "adev")) {
      adev_cols.push_back(i);
    }
  }

  for (const auto& row : table.rows) {
    if (tau_idx && *tau_idx < row.size()) {
      if (const auto tau = csv_cell_as_double(row[*tau_idx])) {
        if (!summary->has_tau_min || *tau < summary->tau_min) {
          summary->tau_min     = *tau;
          summary->has_tau_min = true;
        }
        if (!summary->has_tau_max || *tau > summary->tau_max) {
          summary->tau_max     = *tau;
          summary->has_tau_max = true;
        }
      }
    }
    for (const std::size_t col : adev_cols) {
      if (col >= row.size()) {
        continue;
      }
      if (csv_cell_is_nan(row[col])) {
        ++summary->adev_nan_count;
      } else if (csv_cell_is_finite_double(row[col])) {
        ++summary->adev_finite_count;
      }
    }
  }
}

std::optional<int> yaml_int(const YAML::Node& n, const char* key) {
  const auto d = yaml_double(n, key);
  if (!d) {
    return std::nullopt;
  }
  return static_cast<int>(*d);
}

void yaml_string_metrics_map(const YAML::Node& quality,
                             ImuArtifactSummary* summary) {
  const YAML::Node metrics = quality["metrics"];
  if (!metrics || !metrics.IsMap()) {
    return;
  }
  for (auto it = metrics.begin(); it != metrics.end(); ++it) {
    const std::string key = it->first.as<std::string>();
    if (it->second.IsScalar()) {
      try {
        summary->metrics[key] = it->second.as<std::string>();
      } catch (const YAML::Exception&) {
        // skip
      }
    }
  }
}

void yaml_imu_checks_map(const YAML::Node& quality, ImuArtifactSummary* summary) {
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

void parse_imu_axis_noise(const YAML::Node& group_node, const char* group,
                          ImuArtifactSummary* summary) {
  if (!group_node || !group_node.IsMap()) {
    return;
  }
  for (const char* axis : {"x", "y", "z"}) {
    const YAML::Node ax = group_node[axis];
    if (!ax || !ax.IsMap()) {
      continue;
    }
    ImuAxisNoiseCoeffs c;
    c.group = group;
    c.axis  = axis;
    if (const auto v = yaml_double(ax, "noise_density")) {
      c.noise_density     = *v;
      c.has_noise_density = true;
    }
    if (const auto v = yaml_double(ax, "random_walk")) {
      c.random_walk     = *v;
      c.has_random_walk = true;
    }
    if (const auto v = yaml_double(ax, "bias_instability")) {
      c.bias_instability     = *v;
      c.has_bias_instability = true;
    }
    if (const auto v = yaml_double(ax, "bias_instability_tau_s")) {
      c.bias_instability_tau_s     = *v;
      c.has_bias_instability_tau_s = true;
    }
    if (const auto v = yaml_double(ax, "fit_residual")) {
      c.fit_residual     = *v;
      c.has_fit_residual = true;
    }
    if (const auto v = yaml_double(ax, "noise_density_converted")) {
      c.noise_density_converted     = *v;
      c.has_noise_density_converted = true;
    }
    if (const auto v = yaml_double(ax, "random_walk_converted")) {
      c.random_walk_converted     = *v;
      c.has_random_walk_converted = true;
    }
    if (const auto v = yaml_double(ax, "bias_instability_converted")) {
      c.bias_instability_converted     = *v;
      c.has_bias_instability_converted = true;
    }
    if (const auto v = yaml_int(ax, "random_walk_fit_index")) {
      c.random_walk_fit_index     = *v;
      c.has_random_walk_fit_index = true;
    }
    if (const auto v = yaml_int(ax, "rate_random_walk_fit_index")) {
      c.rate_random_walk_fit_index     = *v;
      c.has_rate_random_walk_fit_index = true;
    }
    if (const auto v = yaml_int(ax, "bias_fit_index")) {
      c.bias_fit_index     = *v;
      c.has_bias_fit_index = true;
    }
    if (const auto v = yaml_bool(ax, "random_walk_ok")) {
      c.random_walk_ok = *v;
    }
    if (const auto v = yaml_bool(ax, "rate_random_walk_ok")) {
      c.rate_random_walk_ok = *v;
    }
    if (const auto v = yaml_bool(ax, "bias_instability_ok")) {
      c.bias_instability_ok = *v;
    }
    summary->axis_noise.push_back(std::move(c));
  }
}

void parse_imu_allan_metadata(const YAML::Node& result,
                              ImuArtifactSummary* summary) {
  const YAML::Node allan = result["allan"];
  if (!allan || !allan.IsMap()) {
    return;
  }
  summary->allan.method = yaml_string(allan, "method");
  if (const auto v = yaml_bool(allan, "integrated_signal")) {
    summary->allan.integrated_signal     = *v;
    summary->allan.has_integrated_signal = true;
  }
  if (const auto v = yaml_bool(allan, "mean_dt_t0")) {
    summary->allan.mean_dt_t0     = *v;
    summary->allan.has_mean_dt_t0 = true;
  }
  if (const auto v = yaml_size(allan, "max_num_m")) {
    summary->allan.max_num_m     = *v;
    summary->allan.has_max_num_m = true;
  }
}

void parse_imu_diagnostics(const YAML::Node& diag_root,
                           ImuArtifactSummary* summary) {
  ImuDiagnosticsSummary& d = summary->diagnostics;
  d.schema   = yaml_string(diag_root, "schema");
  d.run_id   = yaml_string(diag_root, "run_id");
  d.sensor_id = format_sensor_id(diag_root);

  const YAML::Node imu = diag_root["imu"];
  const YAML::Node src = imu && imu.IsMap() ? imu : diag_root;

  if (const auto v = yaml_size(src, "sample_count")) {
    d.sample_count     = *v;
    d.has_sample_count = true;
  }
  if (const auto v = yaml_double(src, "duration_s")) {
    d.duration_s     = *v;
    d.has_duration_s = true;
  }
  if (const auto v = yaml_double(src, "sample_rate_hz")) {
    d.sample_rate_hz     = *v;
    d.has_sample_rate_hz = true;
  }
  if (const auto v = yaml_bool(src, "timestamp_monotonic")) {
    d.timestamp_monotonic     = *v;
    d.has_timestamp_monotonic = true;
  }
  if (const auto v = yaml_size(src, "duplicate_timestamp_count")) {
    d.duplicate_timestamp_count     = *v;
    d.has_duplicate_timestamp_count = true;
  }
  if (const auto v = yaml_size(src, "non_monotonic_count")) {
    d.non_monotonic_count     = *v;
    d.has_non_monotonic_count = true;
  }
  d.warnings = yaml_string_list(src, "warnings");
  auto rejections = yaml_string_list(src, "rejection_reasons");
  if (rejections.empty()) {
    rejections = yaml_string_list(src, "rejections");
  }
  d.rejection_reasons = std::move(rejections);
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
    parse_quality_summary((*quality)["quality_summary"], &summary);
    parse_gate_results((*quality)["gate_results"], &summary);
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

  parse_quality_diagnostics(dir, bundle, &summary);
  parse_dataset_preflight(dir, bundle, &summary);

  bundle->camera = summary;
}

void parse_imu_summary(const std::filesystem::path& dir,
                       LoadedArtifactBundle* bundle) {
  ImuArtifactSummary summary;

  if (const auto result = load_yaml_file(dir / "result.yaml", bundle)) {
    summary.schema    = yaml_string(*result, "schema");
    summary.sensor_id = format_sensor_id(*result);
    summary.run_id    = yaml_string(*result, "run_id");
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
    parse_imu_allan_metadata(*result, &summary);
    parse_imu_axis_noise((*result)["gyro"], "gyro", &summary);
    parse_imu_axis_noise((*result)["accel"], "accel", &summary);
    summary.warnings = yaml_string_list(*result, "warnings");
    auto rejections  = yaml_string_list(*result, "rejection_reasons");
    if (!rejections.empty()) {
      summary.rejection_reasons = std::move(rejections);
    }
  }

  if (const auto quality = load_yaml_file(dir / "quality.yaml", bundle)) {
    summary.status  = yaml_string(*quality, "status");
    summary.profile = yaml_string(*quality, "profile");
    auto qw = yaml_string_list(*quality, "warnings");
    if (!qw.empty()) {
      summary.warnings = std::move(qw);
    }
    auto qr = yaml_string_list(*quality, "rejection_reasons");
    if (qr.empty()) {
      qr = yaml_string_list(*quality, "rejections");
    }
    if (!qr.empty()) {
      summary.rejection_reasons = std::move(qr);
    }
    yaml_string_metrics_map(*quality, &summary);
    yaml_imu_checks_map(*quality, &summary);
  }

  if (const auto diag = load_yaml_file(dir / "diagnostics.yaml", bundle)) {
    parse_imu_diagnostics(*diag, &summary);
    if (!summary.has_sample_count &&
        summary.diagnostics.has_sample_count) {
      summary.sample_count     = summary.diagnostics.sample_count;
      summary.has_sample_count = true;
    }
    if (!summary.has_duration_s && summary.diagnostics.has_duration_s) {
      summary.duration_s     = summary.diagnostics.duration_s;
      summary.has_duration_s = true;
    }
    if (!summary.has_sample_rate_hz &&
        summary.diagnostics.has_sample_rate_hz) {
      summary.sample_rate_hz     = summary.diagnostics.sample_rate_hz;
      summary.has_sample_rate_hz = true;
    }
    if (summary.sensor_id.empty() &&
        !summary.diagnostics.sensor_id.empty()) {
      summary.sensor_id = summary.diagnostics.sensor_id;
    }
  }

  if (const auto noise_csv =
          parse_csv_file(dir / "allan_noise_summary.csv", bundle)) {
    summary.allan_noise_summary = *noise_csv;
  }

  if (const auto curve_csv = parse_csv_file(dir / "allan_curve.csv", bundle)) {
    summarize_allan_curve_csv(*curve_csv, &summary.allan_curve);
  }

  bundle->imu = summary;
}

void validate_required_files(LoadedArtifactBundle* bundle) {
  for (const auto& f : bundle->files) {
    if (!f.optional && !f.exists) {
      bundle->errors.push_back("missing required file: " + f.name);
    }
  }
}

void warn_indexed_missing_optional_files(const std::filesystem::path& dir,
                                         LoadedArtifactBundle* bundle) {
  const auto arts_path = dir / "artifacts.yaml";
  if (!std::filesystem::is_regular_file(arts_path)) {
    return;
  }
  try {
    const YAML::Node root = YAML::LoadFile(arts_path.string());
    const YAML::Node named = root["named"];
    if (!named || !named.IsMap()) {
      return;
    }
    const YAML::Node residuals = named["reprojection_residuals"];
    if (residuals && residuals.IsScalar()) {
      const auto rel = residuals.as<std::string>();
      const auto path = dir / rel;
      if (!std::filesystem::is_regular_file(path)) {
        bundle->warnings.push_back(
            "artifacts.yaml indexes reprojection_residuals but file is missing: " +
            rel);
      }
    }
    const YAML::Node report = named["calibration_report"];
    if (report && report.IsScalar()) {
      const auto rel = report.as<std::string>();
      const auto path = dir / rel;
      if (!std::filesystem::is_regular_file(path)) {
        bundle->warnings.push_back(
            "artifacts.yaml indexes calibration_report but file is missing: " +
            rel);
      }
    }
    for (const char* key : {"view_quality", "quality_summary",
                            "dataset_view_quality",
                            "dataset_quality_summary"}) {
      const YAML::Node entry = named[key];
      if (entry && entry.IsScalar()) {
        const auto rel = entry.as<std::string>();
        if (!std::filesystem::is_regular_file(dir / rel)) {
          bundle->warnings.push_back(
              std::string("artifacts.yaml indexes ") + key +
              " but file is missing: " + rel);
        }
      }
    }
  } catch (const YAML::Exception&) {
    // ignore parse issues here; required-file validation covers artifacts.yaml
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
    warn_indexed_missing_optional_files(bundle.directory, &bundle);
    parse_camera_summary(bundle.directory, &bundle);
  } else {
    parse_imu_summary(bundle.directory, &bundle);
  }

  return bundle;
}

}  // namespace mscal::gui::workbench

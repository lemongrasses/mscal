#include "mscal/calibration/camera_intrinsics/camera_quality_diagnostics.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

// Consistency factor making MAD comparable to a standard deviation for
// normally distributed data.
constexpr double kMadScale       = 1.4826;
constexpr double kOutlierZScore  = 3.0;
constexpr std::size_t kWorstViewSummaryCount = 5;

double median_of_sorted(const std::vector<double>& sorted) {
  if (sorted.empty()) {
    return 0.0;
  }
  const std::size_t n = sorted.size();
  if (n % 2 == 1) {
    return sorted[n / 2];
  }
  return 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
}

// Nearest-rank percentile (p in [0, 100]) of a sorted sample.
double nearest_rank_percentile(const std::vector<double>& sorted, double p) {
  if (sorted.empty()) {
    return 0.0;
  }
  const double rank = std::ceil(p / 100.0 * static_cast<double>(sorted.size()));
  const std::size_t idx = rank <= 1.0
      ? 0
      : std::min(sorted.size() - 1, static_cast<std::size_t>(rank) - 1);
  return sorted[idx];
}

Expected<std::string> emit(const YAML::Node& root) {
  try {
    std::ostringstream ss;
    ss << root;
    return ss.str();
  } catch (const std::exception& e) {
    return Status::fail(ErrorCode::IoError,
                        std::string{"YAML emit failed: "} + e.what());
  }
}

Status write_file(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream out{path};
  if (!out) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  out << contents;
  return out.good() ? Status{}
                    : Status::fail(ErrorCode::IoError,
                                   "write failed: " + path.string());
}

std::string csv_escape(const std::string& value) {
  if (value.find_first_of(",\"\n") == std::string::npos) {
    return value;
  }
  std::string out = "\"";
  for (const char c : value) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out += c;
    }
  }
  out += "\"";
  return out;
}

std::string fmt_double(double v) {
  if (!std::isfinite(v)) {
    return "nan";
  }
  std::ostringstream ss;
  ss.precision(17);
  ss << v;
  return ss.str();
}

}  // namespace

CameraQualityDiagnostics compute_camera_quality_diagnostics(
    const CameraReprojectionReport& report) {
  CameraQualityDiagnostics diag;
  diag.sensor_id    = report.sensor_id;
  diag.solver_name  = report.solver_name;
  diag.camera_model = report.camera_model;

  diag.view_count              = report.views.size();
  diag.total_observation_count = report.total_point_count;
  diag.overall_rmse_px         = report.rmse_px;
  diag.mean_error_px           = report.mean_error_px;
  diag.max_error_px            = report.max_error_px;

  diag.views.reserve(report.views.size());
  for (const auto& v : report.views) {
    CameraViewQualityDiagnostics dv;
    dv.view_index    = v.view_index;
    dv.frame_path    = v.frame_path;
    dv.timestamp_ns  = v.timestamp_ns;
    dv.pose_ok       = v.pose_ok;
    dv.point_count   = v.point_count;
    dv.rmse_px       = v.rmse_px;
    dv.mean_error_px = v.mean_error_px;
    dv.max_error_px  = v.max_error_px;
    diag.views.push_back(std::move(dv));
  }

  if (diag.views.empty()) {
    return diag;
  }

  std::vector<double> rmse_sorted;
  rmse_sorted.reserve(diag.views.size());
  for (const auto& v : diag.views) {
    rmse_sorted.push_back(v.rmse_px);
  }
  std::sort(rmse_sorted.begin(), rmse_sorted.end());

  diag.median_view_rmse_px = median_of_sorted(rmse_sorted);
  diag.p95_view_rmse_px    = nearest_rank_percentile(rmse_sorted, 95.0);
  diag.max_view_rmse_px    = rmse_sorted.back();

  std::vector<double> abs_dev;
  abs_dev.reserve(rmse_sorted.size());
  for (const double r : rmse_sorted) {
    abs_dev.push_back(std::abs(r - diag.median_view_rmse_px));
  }
  std::sort(abs_dev.begin(), abs_dev.end());
  diag.view_rmse_mad_px = median_of_sorted(abs_dev);

  const double robust_sigma = kMadScale * diag.view_rmse_mad_px;
  diag.outlier_threshold_px =
      diag.median_view_rmse_px + kOutlierZScore * robust_sigma;
  for (auto& v : diag.views) {
    if (robust_sigma > 0.0) {
      v.robust_score = (v.rmse_px - diag.median_view_rmse_px) / robust_sigma;
      v.outlier_candidate = v.rmse_px > diag.outlier_threshold_px;
    }
    if (v.outlier_candidate) {
      ++diag.outlier_candidate_count;
    }
  }

  // Rank views worst-first by RMS; ties broken by view_index for stability.
  std::vector<std::size_t> order(diag.views.size());
  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i] = i;
  }
  std::stable_sort(order.begin(), order.end(),
                   [&diag](std::size_t a, std::size_t b) {
                     if (diag.views[a].rmse_px != diag.views[b].rmse_px) {
                       return diag.views[a].rmse_px > diag.views[b].rmse_px;
                     }
                     return diag.views[a].view_index < diag.views[b].view_index;
                   });
  for (std::size_t rank = 0; rank < order.size(); ++rank) {
    diag.views[order[rank]].worst_rank = rank + 1;
  }

  return diag;
}

std::vector<CameraViewQualityDiagnostics> worst_views_by_rmse(
    const CameraQualityDiagnostics& diagnostics, std::size_t n) {
  std::vector<CameraViewQualityDiagnostics> sorted = diagnostics.views;
  std::stable_sort(sorted.begin(), sorted.end(),
                   [](const CameraViewQualityDiagnostics& a,
                      const CameraViewQualityDiagnostics& b) {
                     return a.worst_rank < b.worst_rank;
                   });
  if (sorted.size() > n) {
    sorted.resize(n);
  }
  return sorted;
}

Expected<std::string> save_camera_view_quality_csv_to_string(
    const CameraQualityDiagnostics& diagnostics) {
  std::ostringstream out;
  out << "worst_rank,view_index,frame_path,timestamp_ns,pose_ok,point_count,"
         "rmse_px,mean_error_px,max_error_px,robust_score,outlier_candidate\n";
  for (const auto& v : worst_views_by_rmse(diagnostics, diagnostics.views.size())) {
    out << v.worst_rank << ',' << v.view_index << ','
        << csv_escape(v.frame_path) << ',' << v.timestamp_ns << ','
        << (v.pose_ok ? "true" : "false") << ',' << v.point_count << ','
        << fmt_double(v.rmse_px) << ',' << fmt_double(v.mean_error_px) << ','
        << fmt_double(v.max_error_px) << ',' << fmt_double(v.robust_score)
        << ',' << (v.outlier_candidate ? "true" : "false") << '\n';
  }
  return out.str();
}

Status save_camera_view_quality_csv_to_file(
    const CameraQualityDiagnostics& diagnostics,
    const std::filesystem::path&    path) {
  auto txt = save_camera_view_quality_csv_to_string(diagnostics);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

Expected<std::string> save_camera_quality_summary_to_string(
    const CameraQualityDiagnostics& diagnostics) {
  YAML::Node root;
  root["schema"]       = diagnostics.schema;
  root["sensor_id"]    = diagnostics.sensor_id;
  root["solver_name"]  = diagnostics.solver_name;
  root["camera_model"] = diagnostics.camera_model;
  root["source"]       = "reprojection_report.yaml";
  root["informational_only"] = true;

  root["view_count"]              = static_cast<int>(diagnostics.view_count);
  root["total_observation_count"] =
      static_cast<int>(diagnostics.total_observation_count);
  root["overall_rmse_px"]     = diagnostics.overall_rmse_px;
  root["mean_error_px"]       = diagnostics.mean_error_px;
  root["max_error_px"]        = diagnostics.max_error_px;
  root["median_view_rmse_px"] = diagnostics.median_view_rmse_px;
  root["p95_view_rmse_px"]    = diagnostics.p95_view_rmse_px;
  root["max_view_rmse_px"]    = diagnostics.max_view_rmse_px;

  YAML::Node outliers;
  outliers["method"] = diagnostics.outlier_method;
  outliers["description"] =
      "view flagged when per-view rmse_px > median + 3 * 1.4826 * MAD of "
      "per-view rmse_px; informational only, no views are removed";
  outliers["view_rmse_mad_px"]  = diagnostics.view_rmse_mad_px;
  outliers["threshold_px"]      = diagnostics.outlier_threshold_px;
  outliers["candidate_count"]   =
      static_cast<int>(diagnostics.outlier_candidate_count);
  YAML::Node candidates{YAML::NodeType::Sequence};
  for (const auto& v : worst_views_by_rmse(diagnostics, diagnostics.views.size())) {
    if (!v.outlier_candidate) {
      continue;
    }
    YAML::Node entry;
    entry["view_index"] = static_cast<int>(v.view_index);
    if (!v.frame_path.empty()) {
      entry["frame_path"] = v.frame_path;
    }
    entry["rmse_px"]      = v.rmse_px;
    entry["robust_score"] = v.robust_score;
    candidates.push_back(entry);
  }
  outliers["candidates"] = candidates;
  root["outlier_candidates"] = outliers;

  YAML::Node worst{YAML::NodeType::Sequence};
  for (const auto& v : worst_views_by_rmse(diagnostics, kWorstViewSummaryCount)) {
    YAML::Node entry;
    entry["worst_rank"] = static_cast<int>(v.worst_rank);
    entry["view_index"] = static_cast<int>(v.view_index);
    if (!v.frame_path.empty()) {
      entry["frame_path"] = v.frame_path;
    }
    entry["timestamp_ns"]  = v.timestamp_ns;
    entry["point_count"]   = static_cast<int>(v.point_count);
    entry["rmse_px"]       = v.rmse_px;
    entry["mean_error_px"] = v.mean_error_px;
    entry["max_error_px"]  = v.max_error_px;
    entry["outlier_candidate"] = v.outlier_candidate;
    worst.push_back(entry);
  }
  root["worst_views"] = worst;

  return emit(root);
}

Status save_camera_quality_summary_to_file(
    const CameraQualityDiagnostics& diagnostics,
    const std::filesystem::path&    path) {
  auto txt = save_camera_quality_summary_to_string(diagnostics);
  if (!txt.ok()) return txt.error();
  return write_file(path, txt.value());
}

}  // namespace mscal::calibration::camera_intrinsics

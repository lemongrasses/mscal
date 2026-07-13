#include "mscal/calibration/camera_intrinsics/camera_calibration_report_markdown.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

#include "mscal/core/error_codes.hpp"
#include "mscal/reports/quality_report.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;
using ::mscal::quality_status_name;

bool is_finite(double v) {
  return std::isfinite(v);
}

std::string fmt_double(double v, int precision = 6) {
  if (!is_finite(v)) {
    return "n/a";
  }
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(precision) << v;
  return ss.str();
}

std::string fmt_size(std::size_t v) {
  return std::to_string(v);
}

std::string fmt_bool(bool v) {
  return v ? "true" : "false";
}

void append_heading(std::ostringstream& out, const std::string& title, int level) {
  out << std::string(static_cast<std::size_t>(level), '#') << ' ' << title << "\n\n";
}

void append_bullet(std::ostringstream& out, const std::string& text) {
  out << "- " << text << '\n';
}

void append_bullet_list(std::ostringstream& out,
                        const std::vector<std::string>& items,
                        const char* empty_label) {
  if (items.empty()) {
    append_bullet(out, empty_label);
  } else {
    for (const auto& item : items) {
      append_bullet(out, item);
    }
  }
  out << '\n';
}

void append_table_row(std::ostringstream& out, const std::string& col0,
                      const std::string& col1) {
  out << "| " << col0 << " | " << col1 << " |\n";
}

std::vector<CameraReprojectionViewReport> top_views_by_max_error(
    const std::vector<CameraReprojectionViewReport>& views, std::size_t n) {
  std::vector<CameraReprojectionViewReport> sorted = views;
  std::sort(sorted.begin(), sorted.end(),
            [](const CameraReprojectionViewReport& a,
               const CameraReprojectionViewReport& b) {
              return a.max_error_px > b.max_error_px;
            });
  if (sorted.size() > n) {
    sorted.resize(n);
  }
  return sorted;
}

void append_summary(std::ostringstream& out,
                    const CameraIntrinsicsCalibrationResult& result,
                    const CameraCalibrationQualityReport& quality,
                    const CameraReprojectionReport* reproj,
                    const CameraReprojectionResidualReport* residual,
                    const CameraQualityDiagnostics* diagnostics) {
  append_heading(out, "Summary", 2);
  append_bullet(out, "sensor_id: " + result.sensor_id.to_string());
  append_bullet(out, "solver_name: " + result.solver_name);
  append_bullet(out, "camera_model: " + result.camera_model);
  if (!result.target_type.empty()) {
    append_bullet(out, "target_type: " + result.target_type);
  }
  append_bullet(out, "image size: " + std::to_string(result.image_width) + " x " +
                            std::to_string(result.image_height));
  append_bullet(out, std::string("quality status: ") +
                            quality_status_name(quality.status));
  append_bullet(out, "profile: " + quality.profile);
  out << '\n';
  append_bullet(out, "generated artifacts:");
  append_bullet(out, "result.yaml");
  append_bullet(out, "quality.yaml");
  if (reproj != nullptr) {
    append_bullet(out, "reprojection_report.yaml");
  }
  if (residual != nullptr) {
    append_bullet(out, "reprojection_residuals.yaml");
  }
  if (diagnostics != nullptr) {
    append_bullet(out, "view_quality.csv");
    append_bullet(out, "quality_summary.yaml");
  }
  append_bullet(out, "calibration_report.md");
  out << '\n';
}

void append_intrinsics(std::ostringstream& out,
                       const CameraIntrinsicsCalibrationResult& result) {
  append_heading(out, "Intrinsics", 2);
  out << "| parameter | value |\n";
  out << "| --- | --- |\n";
  append_table_row(out, "fx", fmt_double(result.fx, 4));
  append_table_row(out, "fy", fmt_double(result.fy, 4));
  append_table_row(out, "cx", fmt_double(result.cx, 4));
  append_table_row(out, "cy", fmt_double(result.cy, 4));
  out << '\n';
  append_bullet(out, "distortion coefficients (radtan):");
  if (result.distortion_coefficients.empty()) {
    append_bullet(out, "n/a");
  } else {
    for (std::size_t i = 0; i < result.distortion_coefficients.size(); ++i) {
      append_bullet(out, "k" + std::to_string(i) + ": " +
                              fmt_double(result.distortion_coefficients[i], 6));
    }
  }
  out << '\n';
}

void append_dataset_counts(std::ostringstream& out,
                           const CameraIntrinsicsCalibrationResult& result,
                           const CameraReprojectionReport* reproj) {
  append_heading(out, "Dataset / Observation Counts", 2);
  append_bullet(out, "view_count: " + fmt_size(result.view_count));
  append_bullet(out, "observation_count: " + fmt_size(result.observation_count));
  if (reproj != nullptr) {
    append_bullet(out, "total_point_count: " + fmt_size(reproj->total_point_count));
  } else {
    append_bullet(out, "total_point_count: n/a");
  }
  append_bullet(out, "image_width: " + std::to_string(result.image_width));
  append_bullet(out, "image_height: " + std::to_string(result.image_height));
  out << '\n';
}

void append_quality_checks_table(std::ostringstream& out,
                                 const CameraCalibrationQualityReport& quality) {
  std::vector<std::pair<std::string, bool>> rows;
  const auto& c = quality.checks;
  rows.emplace_back("result_success_ok", c.result_success_ok);
  rows.emplace_back("intrinsics_finite_ok", c.intrinsics_finite_ok);
  rows.emplace_back("principal_point_in_image_ok", c.principal_point_in_image_ok);
  rows.emplace_back("focal_length_positive_ok", c.focal_length_positive_ok);
  rows.emplace_back("distortion_finite_ok", c.distortion_finite_ok);
  rows.emplace_back("rms_reprojection_error_ok", c.rms_reprojection_error_ok);
  rows.emplace_back("minimum_view_count_ok", c.minimum_view_count_ok);
  rows.emplace_back("minimum_observation_count_ok", c.minimum_observation_count_ok);
  if (quality.reprojection_metrics.populated) {
    rows.emplace_back("reprojection_report_available_ok",
                      c.reprojection_report_available_ok);
    rows.emplace_back("reprojection_rmse_ok", c.reprojection_rmse_ok);
    rows.emplace_back("reprojection_max_error_ok", c.reprojection_max_error_ok);
    rows.emplace_back("reprojection_worst_view_rmse_ok",
                      c.reprojection_worst_view_rmse_ok);
    rows.emplace_back("reprojection_outlier_view_count_ok",
                      c.reprojection_outlier_view_count_ok);
  }
  if (quality.residual_metrics.populated) {
    rows.emplace_back("residual_report_available_ok", c.residual_report_available_ok);
    rows.emplace_back("residual_max_error_ok", c.residual_max_error_ok);
    rows.emplace_back("residual_corner_outlier_count_ok",
                      c.residual_corner_outlier_count_ok);
    rows.emplace_back("residual_severe_corner_count_ok",
                      c.residual_severe_corner_count_ok);
    if (quality.reprojection_metrics.populated) {
      rows.emplace_back("residual_metrics_match_reprojection_ok",
                        c.residual_metrics_match_reprojection_ok);
    }
  }
  if (rows.empty()) {
    return;
  }
  out << "| check | ok |\n";
  out << "| --- | --- |\n";
  for (const auto& row : rows) {
    append_table_row(out, row.first, fmt_bool(row.second));
  }
  out << '\n';
}

void append_gate_decisions_table(std::ostringstream& out,
                                 const CameraCalibrationQualityReport& quality) {
  if (quality.gate_results.empty()) {
    return;
  }
  append_heading(out, "Quality Gate Decisions", 2);
  out << "| gate | measured | threshold | decision | reason |\n";
  out << "| --- | --- | --- | --- | --- |\n";
  for (const auto& gate : quality.gate_results) {
    const std::string measured =
        gate.value.has_value() ? fmt_double(*gate.value) : "n/a";
    std::string threshold = "n/a";
    if (gate.failure_threshold.has_value() && gate.warning_threshold.has_value()) {
      threshold = "warn " + fmt_double(*gate.warning_threshold) + " / fail " +
                  fmt_double(*gate.failure_threshold);
    } else if (gate.failure_threshold.has_value()) {
      threshold = "<= " + fmt_double(*gate.failure_threshold);
    } else if (gate.warning_threshold.has_value()) {
      threshold = "<= " + fmt_double(*gate.warning_threshold);
    }
    const std::string reason =
        gate.reason.empty() ? "n/a" : gate.reason;
    out << "| " << gate.name << " | " << measured << " | " << threshold << " | "
        << gate.decision << " | " << reason << " |\n";
  }
  out << '\n';
}

void append_quality_section(std::ostringstream& out,
                            const CameraCalibrationQualityReport& quality) {
  append_heading(out, "Quality", 2);
  append_bullet(out, std::string("status: ") + quality_status_name(quality.status));
  if (!quality.quality_summary.decision_summary.empty()) {
    append_bullet(out, "decision: " + quality.quality_summary.decision_summary);
  }
  append_bullet(out, "view_count: " + fmt_size(quality.quality_summary.view_count));
  append_bullet(out, "correspondence_count: " +
                  fmt_size(quality.quality_summary.correspondence_count));
  append_bullet(out, "rms_reprojection_error_px: " +
                  fmt_double(quality.quality_summary.rms_reprojection_error_px));
  if (quality.quality_summary.max_reprojection_error_px.has_value()) {
    append_bullet(out, "max_reprojection_error_px: " +
                    fmt_double(*quality.quality_summary.max_reprojection_error_px));
  }
  if (quality.quality_summary.severe_residual_fraction.has_value()) {
    append_bullet(out, "severe_residual_fraction: " +
                    fmt_double(*quality.quality_summary.severe_residual_fraction));
  }
  if (quality.status == QualityStatus::Failed) {
    append_bullet(out, "**QUALITY GATE FAILED**");
    append_bullet(out,
                  "camera-calibrate exits with code 3 when quality status is failed");
  }
  out << '\n';
  append_bullet(out, "warnings:");
  append_bullet_list(out, quality.warnings, "(none)");
  append_bullet(out, "rejection_reasons:");
  append_bullet_list(out, quality.rejection_reasons, "(none)");
  append_gate_decisions_table(out, quality);
  append_quality_checks_table(out, quality);
}

void append_reprojection_metrics(std::ostringstream& out,
                                 const CameraCalibrationQualityReport& quality,
                                 const CameraReprojectionReport* reproj) {
  append_heading(out, "Reprojection Metrics", 2);
  if (reproj == nullptr && !quality.reprojection_metrics.populated) {
    append_bullet(out, "Reprojection report unavailable.");
    out << '\n';
    return;
  }

  const auto& m = quality.reprojection_metrics;
  const bool use_reproj = reproj != nullptr;
  append_bullet(out, "rmse_px: " +
                  (use_reproj ? fmt_double(reproj->rmse_px)
                              : fmt_double(m.reprojection_rmse_px)));
  append_bullet(out, "mean_error_px: " +
                  (use_reproj ? fmt_double(reproj->mean_error_px)
                              : fmt_double(m.reprojection_mean_error_px)));
  append_bullet(out, "median_error_px: " +
                  (use_reproj ? fmt_double(reproj->median_error_px)
                              : fmt_double(m.reprojection_median_error_px)));
  append_bullet(out, "max_error_px: " +
                  (use_reproj ? fmt_double(reproj->max_error_px)
                              : fmt_double(m.reprojection_max_error_px)));
  if (m.populated) {
    append_bullet(out, "worst_view_rmse_px: " + fmt_double(m.worst_view_rmse_px));
    append_bullet(out, "worst_view_max_error_px: " +
                    fmt_double(m.worst_view_max_error_px));
    append_bullet(out, "views_over_max_error_threshold: " +
                    fmt_size(m.views_over_max_error_threshold));
    append_bullet(out, "views_over_rmse_threshold: " +
                    fmt_size(m.views_over_rmse_threshold));
  }
  out << '\n';
}

void append_residual_metrics(std::ostringstream& out,
                             const CameraCalibrationQualityReport& quality,
                             const CameraReprojectionResidualReport* residual) {
  append_heading(out, "Residual Metrics", 2);
  if (!quality.residual_metrics.populated && residual == nullptr) {
    append_bullet(out, "Residual metrics unavailable.");
    out << '\n';
    return;
  }

  const auto& m = quality.residual_metrics;
  append_bullet(out, "residual_rmse_px: " + fmt_double(m.residual_rmse_px));
  append_bullet(out, "residual_mean_error_px: " + fmt_double(m.residual_mean_error_px));
  append_bullet(out, "residual_median_error_px: " +
                  fmt_double(m.residual_median_error_px));
  append_bullet(out, "residual_max_error_px: " + fmt_double(m.residual_max_error_px));
  append_bullet(out, "residual_corner_count: " + fmt_size(m.residual_corner_count));
  append_bullet(out, "corners_over_warning_threshold: " +
                  fmt_size(m.residual_corners_over_warning_threshold));
  append_bullet(out, "corners_over_severe_threshold: " +
                  fmt_size(m.residual_corners_over_severe_threshold));

  if (m.worst_corner_view_index >= 0) {
    out << '\n';
    append_bullet(out, "worst corner:");
    append_bullet(out, "view_index: " + std::to_string(m.worst_corner_view_index));
    append_bullet(out, "frame_path: " +
                    (m.worst_corner_frame_path.empty()
                         ? "n/a"
                         : m.worst_corner_frame_path));
    if (m.worst_corner_id >= 0) {
      append_bullet(out, "id: " + std::to_string(m.worst_corner_id));
    }
    if (m.worst_corner_row >= 0) {
      append_bullet(out, "row: " + std::to_string(m.worst_corner_row));
    }
    if (m.worst_corner_col >= 0) {
      append_bullet(out, "col: " + std::to_string(m.worst_corner_col));
    }
    append_bullet(out,
                  "residual_norm_px: " + fmt_double(m.worst_corner_residual_norm_px));
  } else if (residual != nullptr) {
    append_bullet(out, "worst corner: n/a");
  }
  out << '\n';
}

void append_top_views(std::ostringstream& out,
                      const CameraReprojectionReport* reproj) {
  append_heading(out, "Top Views", 2);
  if (reproj == nullptr || reproj->views.empty()) {
    append_bullet(out, "Top views unavailable.");
    out << '\n';
    return;
  }

  const auto top = top_views_by_max_error(reproj->views, 5);
  out << "| view_index | frame_path | rmse_px | max_error_px | point_count |\n";
  out << "| --- | --- | --- | --- | --- |\n";
  for (const auto& v : top) {
    out << "| " << v.view_index << " | "
        << (v.frame_path.empty() ? "n/a" : v.frame_path) << " | "
        << fmt_double(v.rmse_px) << " | " << fmt_double(v.max_error_px) << " | "
        << fmt_size(v.point_count) << " |\n";
  }
  out << '\n';
}

void append_quality_diagnostics(std::ostringstream& out,
                                const CameraQualityDiagnostics* diag) {
  append_heading(out, "Quality Diagnostics", 2);
  if (diag == nullptr || diag->views.empty()) {
    append_bullet(out, "Quality diagnostics unavailable.");
    out << '\n';
    return;
  }

  append_bullet(out, "calibrated_view_count: " + fmt_size(diag->view_count));
  append_bullet(out, "total_observation_count: " +
                  fmt_size(diag->total_observation_count));
  append_bullet(out, "overall_rmse_px: " + fmt_double(diag->overall_rmse_px));
  append_bullet(out, "median_view_rmse_px: " +
                  fmt_double(diag->median_view_rmse_px));
  append_bullet(out, "p95_view_rmse_px: " + fmt_double(diag->p95_view_rmse_px));
  append_bullet(out, "max_view_rmse_px: " + fmt_double(diag->max_view_rmse_px));
  append_bullet(out, "outlier_candidate_count: " +
                  fmt_size(diag->outlier_candidate_count) +
                  " (informational only; no views were removed)");
  append_bullet(out, "outlier method: " + diag->outlier_method +
                  " - per-view rmse_px > median + 3 * 1.4826 * MAD "
                  "(threshold " + fmt_double(diag->outlier_threshold_px) +
                  " px)");
  out << '\n';

  append_heading(out, "Worst Views by Per-View RMS", 3);
  out << "| worst_rank | view_index | frame_path | point_count | rmse_px | "
         "mean_error_px | max_error_px | outlier_candidate |\n";
  out << "| --- | --- | --- | --- | --- | --- | --- | --- |\n";
  for (const auto& v : worst_views_by_rmse(*diag, 5)) {
    out << "| " << v.worst_rank << " | " << v.view_index << " | "
        << (v.frame_path.empty() ? "n/a" : v.frame_path) << " | "
        << fmt_size(v.point_count) << " | " << fmt_double(v.rmse_px) << " | "
        << fmt_double(v.mean_error_px) << " | " << fmt_double(v.max_error_px)
        << " | " << fmt_bool(v.outlier_candidate) << " |\n";
  }
  out << '\n';
}

void append_dataset_preflight(std::ostringstream& out,
                              const CameraDatasetPreflight* pre) {
  append_heading(out, "Dataset Preflight", 2);
  if (pre == nullptr) {
    append_bullet(out, "Dataset preflight diagnostics unavailable.");
    out << '\n';
    return;
  }
  append_bullet(out, "readiness: " + pre->readiness +
                  " (advisory only; does not replace the quality gate)");
  append_bullet(out, "total_input_frame_count: " +
                  fmt_size(pre->total_input_frame_count));
  append_bullet(out, "detected_view_count: " +
                  fmt_size(pre->detected_view_count));
  append_bullet(out, "detection_ratio: " + fmt_double(pre->detection_ratio));
  append_bullet(out, "total_observation_count: " +
                  fmt_size(pre->total_observation_count));
  if (pre->geometry_available) {
    append_bullet(out, "covered_cells_3x3: " +
                    fmt_size(pre->covered_cell_count) + "/9");
    append_bullet(out, "scale bins (log2 bbox area): " +
                    fmt_size(pre->scale_bin_count));
    append_bullet(out, "orientation bins (30 deg, image-space proxy): " +
                    fmt_size(pre->orientation_bin_count));
    append_bullet(out, "redundancy_candidates: " +
                    fmt_size(pre->redundancy_candidate_count) +
                    " (advisory; nothing removed)");
  } else {
    append_bullet(out, "geometry metrics unavailable (image size unknown)");
  }
  out << '\n';
  append_bullet(out, "advisory findings:");
  append_bullet_list(out, pre->findings, "(none)");
}

void append_notes(std::ostringstream& out) {
  append_heading(out, "Notes", 2);
  append_bullet(out, "Residual convention: projected - observed");
  append_bullet(out,
                 "This report is derived from machine-readable YAML artifacts.");
  append_bullet(out, "No image data or per-corner dumps are included.");
  out << '\n';
}

}  // namespace

Expected<std::string> save_camera_calibration_report_markdown_to_string(
    const CameraIntrinsicsCalibrationResult& result,
    const CameraCalibrationQualityReport&    quality,
    const CameraReprojectionReport*          reprojection_report,
    const CameraReprojectionResidualReport*  residual_report,
    const CameraQualityDiagnostics*          quality_diagnostics,
    const CameraDatasetPreflight*            dataset_preflight) {
  (void)residual_report;
  std::ostringstream out;
  append_heading(out, "Camera Calibration Report", 1);
  append_summary(out, result, quality, reprojection_report, residual_report,
                 quality_diagnostics);
  append_intrinsics(out, result);
  append_dataset_counts(out, result, reprojection_report);
  append_dataset_preflight(out, dataset_preflight);
  append_quality_section(out, quality);
  append_reprojection_metrics(out, quality, reprojection_report);
  append_residual_metrics(out, quality, residual_report);
  append_top_views(out, reprojection_report);
  append_quality_diagnostics(out, quality_diagnostics);
  append_notes(out);
  return out.str();
}

Status save_camera_calibration_report_markdown_to_file(
    const CameraIntrinsicsCalibrationResult& result,
    const CameraCalibrationQualityReport&    quality,
    const CameraReprojectionReport*          reprojection_report,
    const CameraReprojectionResidualReport*  residual_report,
    const std::filesystem::path&             path,
    const CameraQualityDiagnostics*          quality_diagnostics,
    const CameraDatasetPreflight*            dataset_preflight) {
  auto text = save_camera_calibration_report_markdown_to_string(
      result, quality, reprojection_report, residual_report,
      quality_diagnostics, dataset_preflight);
  if (!text.ok()) {
    return text.error();
  }
  std::ofstream file(path);
  if (!file) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open file for write: " + path.string());
  }
  file << text.value();
  return file.good() ? Status{}
                     : Status::fail(ErrorCode::IoError,
                                    "write failed: " + path.string());
}

}  // namespace mscal::calibration::camera_intrinsics

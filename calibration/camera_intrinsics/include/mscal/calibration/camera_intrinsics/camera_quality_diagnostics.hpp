// camera_quality_diagnostics — per-view calibration quality diagnostics (M7a).
//
// Derived entirely from an existing CameraReprojectionReport; never touches
// solver inputs or outputs. Outlier candidates are informational only: they
// are flagged with a robust median/MAD rule and are never removed.
//
// Serialization (view_quality.csv + quality_summary.yaml) is confined to
// camera_quality_diagnostics.cpp.

#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_reprojection_report.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

struct CameraViewQualityDiagnostics {
  std::size_t  view_index{0};
  std::string  frame_path;
  std::int64_t timestamp_ns{0};
  bool         pose_ok{false};
  std::size_t  point_count{0};    // valid target observations in this view
  double       rmse_px{0.0};      // per-view reprojection RMS
  double       mean_error_px{0.0};
  double       max_error_px{0.0};
  std::size_t  worst_rank{0};     // 1 = worst per-view RMS
  bool         outlier_candidate{false};
  double       robust_score{0.0}; // (rmse - median) / (1.4826 * MAD); 0 if MAD == 0
};

struct CameraQualityDiagnostics {
  std::string schema{"mscal.camera_quality_summary.v1"};
  std::string sensor_id;
  std::string solver_name;
  std::string camera_model;

  // Aggregates over calibrated views (from the reprojection report).
  std::size_t view_count{0};
  std::size_t total_observation_count{0};
  double      overall_rmse_px{0.0};
  double      mean_error_px{0.0};
  double      max_error_px{0.0};
  double      median_view_rmse_px{0.0};
  double      p95_view_rmse_px{0.0};  // nearest-rank 95th percentile
  double      max_view_rmse_px{0.0};

  // Robust outlier-candidate identification (informational only).
  // A view is a candidate when
  //   rmse_px > median(view rmse) + 3 * 1.4826 * MAD(view rmse)
  // with MAD the median absolute deviation. MAD == 0 flags nothing.
  std::string outlier_method{"median_mad_z3"};
  double      view_rmse_mad_px{0.0};
  double      outlier_threshold_px{0.0};
  std::size_t outlier_candidate_count{0};

  // Per-view diagnostics in original view order.
  std::vector<CameraViewQualityDiagnostics> views;
};

/// Compute diagnostics from an existing reprojection report. Pure function:
/// does not modify the report and never changes calibration results.
CameraQualityDiagnostics compute_camera_quality_diagnostics(
    const CameraReprojectionReport& report);

/// Views sorted worst-first by per-view RMS (rank 1 first), truncated to n.
std::vector<CameraViewQualityDiagnostics> worst_views_by_rmse(
    const CameraQualityDiagnostics& diagnostics, std::size_t n);

::mscal::Expected<std::string> save_camera_view_quality_csv_to_string(
    const CameraQualityDiagnostics& diagnostics);

::mscal::Status save_camera_view_quality_csv_to_file(
    const CameraQualityDiagnostics& diagnostics,
    const std::filesystem::path&    path);

::mscal::Expected<std::string> save_camera_quality_summary_to_string(
    const CameraQualityDiagnostics& diagnostics);

::mscal::Status save_camera_quality_summary_to_file(
    const CameraQualityDiagnostics& diagnostics,
    const std::filesystem::path&    path);

}  // namespace mscal::calibration::camera_intrinsics

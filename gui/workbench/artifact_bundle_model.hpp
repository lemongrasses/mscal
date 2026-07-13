// artifact_bundle_model.hpp — GUI-side artifact bundle summary (M5g/M5h/M6d3).
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class ArtifactBundleType {
  Unknown,
  CameraCalibrate,
  ImuCalibrate,
};

const char* artifact_bundle_type_name(ArtifactBundleType type);

struct ArtifactFileStatus {
  std::string              name;
  std::filesystem::path    path;
  bool                     exists{false};
  bool                     optional{false};
};

struct CameraReprojectionViewSummary {
  std::size_t              view_index{0};
  std::string              frame_path;
  std::optional<int64_t>   timestamp_ns;
  bool                     pose_ok{false};
  bool                     has_pose_ok{false};
  std::size_t              point_count{0};
  bool                     has_point_count{false};
  double                   rmse_px{0.0};
  double                   mean_error_px{0.0};
  double                   max_error_px{0.0};
  bool                     has_rmse_px{false};
  bool                     has_mean_error_px{false};
  bool                     has_max_error_px{false};
  std::vector<std::string> warnings;
};

// quality_summary block from quality.yaml (M6a2 / M6d3).
struct CameraQualitySummary {
  std::optional<int>    view_count;
  std::optional<int>    correspondence_count;
  std::optional<double> rms_reprojection_error_px;
  std::optional<double> max_reprojection_error_px;
  std::optional<double> mean_reprojection_error_px;
  std::optional<double> median_reprojection_error_px;
  std::optional<int>    severe_residual_count;
  std::optional<double> severe_residual_fraction;
  std::string           decision_summary;
};

// One entry from gate_results in quality.yaml (M6a2 / M6d3).
struct CameraQualityGateResult {
  std::string           name;
  std::string           decision;  // "pass" | "warning" | "fail"
  std::optional<double> value;
  std::optional<double> warning_threshold;
  std::optional<double> failure_threshold;
  std::string           reason;
};

// One worst-view row from quality_summary.yaml (M7a).
struct CameraQualityDiagnosticsView {
  std::optional<int>    worst_rank;
  std::optional<int>    view_index;
  std::string           frame_path;
  std::optional<int>    point_count;
  std::optional<double> rmse_px;
  std::optional<double> mean_error_px;
  std::optional<double> max_error_px;
  std::optional<bool>   outlier_candidate;
};

// quality_summary.yaml (M7a). Optional artifact: bundles written before M7a
// do not contain it and must load with available == false.
struct CameraQualityDiagnosticsSummary {
  bool                  available{false};
  std::string           schema;
  std::optional<int>    view_count;
  std::optional<int>    total_observation_count;
  std::optional<double> overall_rmse_px;
  std::optional<double> median_view_rmse_px;
  std::optional<double> p95_view_rmse_px;
  std::optional<double> max_view_rmse_px;
  std::string           outlier_method;
  std::string           outlier_description;
  std::optional<double> outlier_threshold_px;
  std::optional<int>    outlier_candidate_count;
  std::vector<CameraQualityDiagnosticsView> worst_views;
};

// dataset_quality_summary.yaml (M7b). Optional advisory preflight artifact:
// bundles written before M7b do not contain it and must load with
// available == false.
struct CameraDatasetPreflightSummary {
  bool                  available{false};
  std::string           schema;
  std::string           readiness;  // ready | caution | insufficient
  std::optional<int>    total_input_frame_count;
  std::optional<int>    detected_view_count;
  std::optional<double> detection_ratio;
  std::optional<int>    total_observation_count;
  std::optional<bool>   geometry_available;
  std::optional<int>    covered_cell_count;
  std::optional<bool>   center_covered;
  std::optional<int>    corner_covered_count;
  std::optional<int>    scale_bin_count;
  std::optional<int>    orientation_bin_count;
  std::optional<int>    redundancy_candidate_count;
  std::vector<std::string> findings;
};

struct CameraArtifactSummary {
  // result.yaml
  std::string schema;
  std::string sensor_id;
  std::string solver_name;
  std::string camera_model;
  std::size_t image_width{0};
  std::size_t image_height{0};
  bool        has_image_width{false};
  bool        has_image_height{false};
  double      fx{0.0};
  double      fy{0.0};
  double      cx{0.0};
  double      cy{0.0};
  bool        has_fx{false};
  bool        has_fy{false};
  bool        has_cx{false};
  bool        has_cy{false};
  std::vector<double> distortion_coefficients;
  double      rms_reprojection_error{0.0};
  bool        has_rms{false};
  std::size_t view_count{0};
  std::size_t observation_count{0};
  bool        has_view_count{false};
  bool        has_observation_count{false};

  // quality.yaml
  std::string status;
  std::string profile;
  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
  std::map<std::string, bool> checks;
  std::optional<CameraQualitySummary>    quality_summary_data;
  std::vector<CameraQualityGateResult>   gate_results;
  double      reprojection_rmse_px{0.0};
  double      reprojection_mean_error_px{0.0};
  double      reprojection_median_error_px{0.0};
  double      reprojection_max_error_px{0.0};
  double      worst_view_rmse_px{0.0};
  double      worst_view_max_error_px{0.0};
  std::size_t views_over_max_error_threshold{0};
  std::size_t views_over_rmse_threshold{0};
  bool        has_reproj_rmse{false};
  bool        has_reproj_mean{false};
  bool        has_reproj_median{false};
  bool        has_reproj_max{false};
  bool        has_worst_view_rmse{false};
  bool        has_worst_view_max{false};
  bool        has_views_over_max{false};
  bool        has_views_over_rmse{false};

  // reprojection_report.yaml (global)
  double      report_rmse_px{0.0};
  double      report_mean_error_px{0.0};
  double      report_median_error_px{0.0};
  double      report_max_error_px{0.0};
  std::size_t report_total_point_count{0};
  bool        has_report_rmse{false};
  bool        has_report_mean{false};
  bool        has_report_median{false};
  bool        has_report_max{false};
  bool        has_report_total_points{false};

  std::vector<CameraReprojectionViewSummary> views;

  // quality_summary.yaml (M7a, optional)
  CameraQualityDiagnosticsSummary quality_diagnostics;

  // dataset_quality_summary.yaml (M7b, optional)
  CameraDatasetPreflightSummary dataset_preflight;
};

struct ImuAxisNoiseCoeffs {
  std::string group;  // gyro | accel
  std::string axis;   // x | y | z
  double      noise_density{0.0};
  double      random_walk{0.0};
  double      bias_instability{0.0};
  double      bias_instability_tau_s{0.0};
  double      fit_residual{0.0};
  double      noise_density_converted{0.0};
  double      random_walk_converted{0.0};
  double      bias_instability_converted{0.0};
  int         random_walk_fit_index{-1};
  int         rate_random_walk_fit_index{-1};
  int         bias_fit_index{-1};
  std::optional<bool> random_walk_ok;
  std::optional<bool> rate_random_walk_ok;
  std::optional<bool> bias_instability_ok;
  bool has_noise_density{false};
  bool has_random_walk{false};
  bool has_bias_instability{false};
  bool has_bias_instability_tau_s{false};
  bool has_fit_residual{false};
  bool has_noise_density_converted{false};
  bool has_random_walk_converted{false};
  bool has_bias_instability_converted{false};
  bool has_random_walk_fit_index{false};
  bool has_rate_random_walk_fit_index{false};
  bool has_bias_fit_index{false};
};

struct ImuAllanMetadata {
  std::string method;
  bool        integrated_signal{false};
  bool        mean_dt_t0{false};
  std::size_t max_num_m{0};
  bool        has_integrated_signal{false};
  bool        has_mean_dt_t0{false};
  bool        has_max_num_m{false};
};

struct ParsedCsvTable {
  std::vector<std::string>              columns;
  std::vector<std::vector<std::string>> rows;
};

struct ImuAllanCurveSummary {
  ParsedCsvTable allan_curve;
  ParsedCsvTable preview_rows;
  std::size_t    row_count{0};
  std::size_t    adev_finite_count{0};
  std::size_t    adev_nan_count{0};
  double         tau_min{0.0};
  double         tau_max{0.0};
  bool           has_tau_min{false};
  bool           has_tau_max{false};
};

struct ImuDiagnosticsSummary {
  std::string schema;
  std::string sensor_id;
  std::string run_id;
  std::size_t sample_count{0};
  double      duration_s{0.0};
  double      sample_rate_hz{0.0};
  bool        timestamp_monotonic{false};
  std::size_t duplicate_timestamp_count{0};
  std::size_t non_monotonic_count{0};
  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
  bool has_sample_count{false};
  bool has_duration_s{false};
  bool has_sample_rate_hz{false};
  bool has_timestamp_monotonic{false};
  bool has_duplicate_timestamp_count{false};
  bool has_non_monotonic_count{false};
};

struct ImuArtifactSummary {
  // result.yaml
  std::string schema;
  std::string sensor_id;
  std::string run_id;
  std::size_t sample_count{0};
  double      duration_s{0.0};
  double      sample_rate_hz{0.0};
  bool        has_sample_count{false};
  bool        has_duration_s{false};
  bool        has_sample_rate_hz{false};
  ImuAllanMetadata allan;

  // quality.yaml
  std::string status;
  std::string profile;
  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
  std::map<std::string, std::string> metrics;
  std::map<std::string, bool>        checks;

  // diagnostics.yaml
  ImuDiagnosticsSummary diagnostics;

  // CSV
  ParsedCsvTable        allan_noise_summary;
  ImuAllanCurveSummary  allan_curve;

  std::vector<ImuAxisNoiseCoeffs> axis_noise;
};

struct LoadedArtifactBundle {
  ArtifactBundleType                  type{ArtifactBundleType::Unknown};
  std::filesystem::path               directory;
  std::vector<ArtifactFileStatus>     files;
  std::optional<CameraArtifactSummary> camera;
  std::optional<ImuArtifactSummary>    imu;
  std::vector<std::string>             warnings;
  std::vector<std::string>             errors;
};

bool bundle_load_ok(const LoadedArtifactBundle& bundle);

/// Top N views by max_error_px (descending); views without max sort last.
std::vector<CameraReprojectionViewSummary> top_views_by_max_error(
    const std::vector<CameraReprojectionViewSummary>& views, std::size_t n);

}  // namespace mscal::gui::workbench

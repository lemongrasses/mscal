// artifact_bundle_model.hpp — GUI-side artifact bundle summary (M5g/M5h).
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
};

struct ImuArtifactSummary {
  std::string sensor_id;
  std::string status;
  std::size_t sample_count{0};
  double      duration_s{0.0};
  double      sample_rate_hz{0.0};
  std::size_t allan_curve_rows{0};
  std::size_t allan_noise_summary_rows{0};
  bool        has_sample_count{false};
  bool        has_duration_s{false};
  bool        has_sample_rate_hz{false};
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

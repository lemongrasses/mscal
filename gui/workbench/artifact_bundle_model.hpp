// artifact_bundle_model.hpp — GUI-side artifact bundle summary (M5g).
#pragma once

#include <cstddef>
#include <filesystem>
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

struct CameraArtifactSummary {
  std::string sensor_id;
  std::string status;
  double      fx{0.0};
  double      fy{0.0};
  double      cx{0.0};
  double      cy{0.0};
  double      rms_reprojection_error{0.0};
  double      reprojection_rmse_px{0.0};
  double      reprojection_max_error_px{0.0};
  std::size_t view_count{0};
  std::size_t observation_count{0};
  bool        has_fx{false};
  bool        has_fy{false};
  bool        has_cx{false};
  bool        has_cy{false};
  bool        has_rms{false};
  bool        has_reproj_rmse{false};
  bool        has_reproj_max{false};
  bool        has_view_count{false};
  bool        has_observation_count{false};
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

}  // namespace mscal::gui::workbench

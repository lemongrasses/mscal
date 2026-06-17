// camera_overlay_model.hpp — camera overlay / target observations (M5m/M5n/M6d2).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

// AprilGrid tag-grid dimensions extracted from target_config in
// target_observations.yaml. Used by the overlay to format tag-aware corner
// labels (M6d2).
struct AprilGridLabelConfig {
  int tag_rows{0};
  int tag_cols{0};
};

struct CameraCornerObservation {
  int    id{0};
  int    row{0};
  int    col{0};
  double image_x{0.0};
  double image_y{0.0};
  double object_x{0.0};
  double object_y{0.0};
  double object_z{0.0};
};

struct CameraObservationFrame {
  std::size_t              frame_index{0};
  std::string              frame_path;
  std::optional<int64_t>   timestamp_ns;
  std::string              target_type;
  bool                     success{false};
  bool                     has_success{false};
  std::size_t              corner_count{0};
  bool                     has_corner_count{false};
  std::vector<CameraCornerObservation> corners;
  std::vector<std::string> warnings;
};

struct CameraTargetObservations {
  std::filesystem::path    source_path;
  std::string              schema;
  std::string              sensor_id;
  std::string              detector_name;
  std::string              target_type;
  std::size_t              frame_count{0};
  std::size_t              successful_frame_count{0};
  std::size_t              failed_frame_count{0};
  std::size_t              observation_count{0};
  std::optional<AprilGridLabelConfig> aprilgrid_label_config;
  std::vector<CameraObservationFrame> frames;
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

struct CameraOverlayInputs {
  std::filesystem::path image_directory;
  std::filesystem::path target_observations_path;
};

enum class CameraOverlayMatchKind {
  Unmatched,
  ExactPath,
  Basename,
  FrameIndex,
  Timestamp,
};

struct CameraOverlayMatch {
  CameraOverlayMatchKind   kind{CameraOverlayMatchKind::Unmatched};
  std::optional<std::size_t> observation_index;
  std::optional<std::size_t> reprojection_view_index;
  std::filesystem::path    resolved_image_path;
};

struct TargetObservationsAssociationSummary {
  std::size_t matched_by_frame_path{0};
  std::size_t unmatched_observations{0};
  std::size_t unmatched_reprojection_views{0};
};

struct CameraOverlaySource {
  std::vector<CameraObservationFrame> frames;
  std::vector<CameraOverlayMatch>     matches;
};

bool target_observations_load_ok(const CameraTargetObservations& doc);

std::size_t total_corner_count(const CameraTargetObservations& doc);

TargetObservationsAssociationSummary summarize_observations_vs_reprojection(
    const CameraTargetObservations& observations,
    const std::vector<CameraReprojectionViewSummary>& reprojection_views);

}  // namespace mscal::gui::workbench

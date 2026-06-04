// camera_overlay_model.hpp — planned camera overlay types (M5m stub, GUI-only).
//
// Design: docs/native_gui_camera_overlay_design.md
// No parser or rendering in M5m.

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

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
  std::vector<CameraCornerObservation> corners;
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

/// Loaded observations + association index (parser in M5n).
struct CameraOverlaySource {
  std::vector<CameraObservationFrame> frames;
  std::vector<CameraOverlayMatch>     matches;
};

}  // namespace mscal::gui::workbench

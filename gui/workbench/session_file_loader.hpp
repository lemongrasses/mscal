// session_file_loader.hpp — read-only mscal.gui_session.v1 loader (M5af).
#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "workbench/session_file_model.hpp"

namespace mscal::gui::workbench {

constexpr const char* kGuiSessionSchemaV1 = "mscal.gui_session.v1";
constexpr const char* kGuiSessionTypeCameraCalibrationReview =
    "camera_calibration_review";
constexpr const char* kGuiSessionTypeImuAllanReview = "imu_allan_review";

/// Parsed session with resolved paths (relative to session file directory).
struct LoadedGuiSessionDocument {
  GuiSessionDocument document;
  std::filesystem::path session_path;
  std::filesystem::path base_directory;

  std::filesystem::path resolved_artifact_bundle_dir;
  std::optional<std::filesystem::path> resolved_target_observations;
  std::optional<std::filesystem::path> resolved_image_dir;
  std::optional<std::filesystem::path> resolved_residual_artifact;
  std::optional<std::filesystem::path> resolved_calibration_report;

  bool overlay_block_present{false};
  CameraGuiSessionOverlay              overlay{};

  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

bool gui_session_load_ok(const LoadedGuiSessionDocument& loaded);

LoadedGuiSessionDocument load_gui_session_file(
    const std::filesystem::path& session_path);

}  // namespace mscal::gui::workbench

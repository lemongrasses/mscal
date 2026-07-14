// session_file_writer.hpp — write mscal.gui_session.v1 sessions (M5ag).
#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "workbench/artifact_bundle_model.hpp"
#include "workbench/session_file_model.hpp"

namespace mscal::gui::workbench {

struct SaveGuiSessionResult {
  bool                     ok{false};
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

/// Serialize a path for session YAML (relative to session parent when possible).
std::string serialize_session_path(const std::filesystem::path& target,
                                   const std::filesystem::path& session_file_parent,
                                   bool                         prefer_relative);

/// Build document from current camera panel / bundle state.
SaveGuiSessionResult build_camera_gui_session_document(
    GuiSessionDocument*                            out,
    const std::filesystem::path&                   artifact_bundle_dir,
    const std::string&                             session_name,
    const std::vector<CameraReprojectionViewSummary>* reproj_views);

SaveGuiSessionResult build_imu_gui_session_document(
    GuiSessionDocument* out,
    const std::filesystem::path& artifact_bundle_dir,
    const std::string& session_name);

SaveGuiSessionResult save_gui_session_file(const GuiSessionDocument&    document,
                                           const std::filesystem::path& output_path,
                                           bool prefer_relative_paths);

}  // namespace mscal::gui::workbench

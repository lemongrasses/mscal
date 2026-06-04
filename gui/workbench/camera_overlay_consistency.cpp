// camera_overlay_consistency.cpp — overlay alignment diagnostics (M5r).

#include "workbench/camera_overlay_consistency.hpp"

#include <cctype>
#include <filesystem>

namespace mscal::gui::workbench {

const char* overlay_tristate_match_label(OverlayTriStateMatch match) {
  switch (match) {
    case OverlayTriStateMatch::Yes:
      return "yes";
    case OverlayTriStateMatch::No:
      return "no";
    default:
      return "n/a";
  }
}

const char* overlay_workflow_state_label(OverlayWorkflowState state) {
  switch (state) {
    case OverlayWorkflowState::Ready:
      return "ready";
    case OverlayWorkflowState::MissingObservations:
      return "missing observations";
    case OverlayWorkflowState::MissingImageDirectory:
      return "missing image directory";
    case OverlayWorkflowState::ImageNotLoaded:
      return "image not loaded";
    case OverlayWorkflowState::PathMismatch:
      return "path mismatch";
    default:
      return "no selected frame";
  }
}

std::string frame_path_basename_key(const std::string& path) {
  if (path.empty()) {
    return {};
  }
  std::string base = std::filesystem::path(path).filename().string();
  for (char& c : base) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return base;
}

OverlayTriStateMatch compare_frame_path_basenames(const std::string& left,
                                                 const std::string& right) {
  const std::string a = frame_path_basename_key(left);
  const std::string b = frame_path_basename_key(right);
  if (a.empty() || b.empty()) {
    return OverlayTriStateMatch::Na;
  }
  return a == b ? OverlayTriStateMatch::Yes : OverlayTriStateMatch::No;
}

namespace {

void add_mismatch_note(OverlayConsistencyReport* report, const char* relation,
                       const std::string& left_base, const std::string& right_base) {
  report->mismatch_notes.push_back(std::string(relation) + ": '" + left_base +
                                   "' vs '" + right_base + "'");
}

}  // namespace

OverlayConsistencyReport compute_overlay_consistency(
    const CameraReprojectionViewSummary* reprojection_view,
    const CameraTargetObservations*          observations,
    int                                      selected_observation_frame,
    const LoadedCameraImage*                 loaded_image,
    bool                                     has_image_directory,
    bool                                     observations_load_ok,
    CameraOverlayAssociationKind             association_kind) {
  OverlayConsistencyReport report;
  report.match_kind = camera_overlay_association_kind_label(association_kind);

  if (reprojection_view != nullptr) {
    report.reprojection_frame_path = reprojection_view->frame_path;
  }
  if (observations != nullptr && selected_observation_frame >= 0 &&
      selected_observation_frame <
          static_cast<int>(observations->frames.size())) {
    report.observation_frame_path =
        observations->frames[static_cast<std::size_t>(selected_observation_frame)]
            .frame_path;
  }
  if (loaded_image != nullptr && loaded_image->texture_valid) {
    report.loaded_image_path = loaded_image->path.string();
  }

  if (!observations_load_ok) {
    report.state = OverlayWorkflowState::MissingObservations;
    return report;
  }
  if (selected_observation_frame < 0 ||
      observations == nullptr ||
      selected_observation_frame >= static_cast<int>(observations->frames.size())) {
    report.state = OverlayWorkflowState::NoSelectedFrame;
    return report;
  }
  if (!has_image_directory) {
    report.state = OverlayWorkflowState::MissingImageDirectory;
    return report;
  }

  const std::string obs_path = report.observation_frame_path;
  const std::string reproj_path = report.reprojection_frame_path;
  const std::string image_path  = report.loaded_image_path;

  report.reproj_obs_basename =
      compare_frame_path_basenames(reproj_path, obs_path);
  report.obs_image_basename = compare_frame_path_basenames(obs_path, image_path);
  report.reproj_image_basename =
      compare_frame_path_basenames(reproj_path, image_path);

  const std::string reproj_base = frame_path_basename_key(reproj_path);
  const std::string obs_base    = frame_path_basename_key(obs_path);
  const std::string image_base  = frame_path_basename_key(image_path);

  if (report.reproj_obs_basename == OverlayTriStateMatch::No) {
    add_mismatch_note(&report, "reprojection view vs observation", reproj_base,
                      obs_base);
  }
  if (loaded_image != nullptr && loaded_image->texture_valid &&
      report.obs_image_basename == OverlayTriStateMatch::No) {
    add_mismatch_note(&report, "observation vs loaded image", obs_base, image_base);
  }
  if (loaded_image != nullptr && loaded_image->texture_valid &&
      report.reproj_image_basename == OverlayTriStateMatch::No) {
    add_mismatch_note(&report, "reprojection view vs loaded image", reproj_base,
                      image_base);
  }

  if (loaded_image == nullptr || !loaded_image->texture_valid) {
    report.state = OverlayWorkflowState::ImageNotLoaded;
    return report;
  }

  if (!report.mismatch_notes.empty()) {
    report.state = OverlayWorkflowState::PathMismatch;
    return report;
  }

  report.state = OverlayWorkflowState::Ready;
  return report;
}

}  // namespace mscal::gui::workbench

// camera_overlay_model.cpp — overlay model helpers (M5n).

#include "workbench/camera_overlay_model.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>

namespace mscal::gui::workbench {
namespace {

std::string path_basename_key(const std::string& path) {
  if (path.empty()) {
    return {};
  }
  std::filesystem::path p(path);
  std::string base = p.filename().string();
  for (char& c : base) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return base;
}

}  // namespace

bool target_observations_load_ok(const CameraTargetObservations& doc) {
  return doc.errors.empty() && !doc.frames.empty();
}

std::size_t total_corner_count(const CameraTargetObservations& doc) {
  std::size_t n = 0;
  for (const auto& frame : doc.frames) {
    n += frame.corners.size();
  }
  return n;
}

TargetObservationsAssociationSummary summarize_observations_vs_reprojection(
    const CameraTargetObservations& observations,
    const std::vector<CameraReprojectionViewSummary>& reprojection_views) {
  TargetObservationsAssociationSummary summary;

  std::vector<bool> view_matched(reprojection_views.size(), false);

  for (const auto& frame : observations.frames) {
    const std::string obs_key = path_basename_key(frame.frame_path);
    bool matched = false;
    for (std::size_t vi = 0; vi < reprojection_views.size(); ++vi) {
      const auto& view = reprojection_views[vi];
      if (obs_key.empty()) {
        continue;
      }
      if (path_basename_key(view.frame_path) == obs_key) {
        matched           = true;
        view_matched[vi] = true;
        break;
      }
    }
    if (matched) {
      ++summary.matched_by_frame_path;
    } else {
      ++summary.unmatched_observations;
    }
  }

  for (bool m : view_matched) {
    if (!m) {
      ++summary.unmatched_reprojection_views;
    }
  }

  return summary;
}

}  // namespace mscal::gui::workbench

// camera_overlay_association.cpp — reprojection view ↔ observation matching (M5q).

#include "workbench/camera_overlay_association.hpp"

#include <cctype>
#include <filesystem>

namespace mscal::gui::workbench {
namespace {

std::string path_basename_key(const std::string& path) {
  if (path.empty()) {
    return {};
  }
  std::string base = std::filesystem::path(path).filename().string();
  for (char& c : base) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return base;
}

std::string normalize_path_key(const std::string& path) {
  if (path.empty()) {
    return {};
  }
  std::string normalized = std::filesystem::path(path).lexically_normal().generic_string();
  for (char& c : normalized) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return normalized;
}

void set_unique_match(CameraOverlayAssociationResult* result,
                      CameraOverlayAssociationKind kind, std::size_t index) {
  result->kind               = kind;
  result->observation_index = index;
}

}  // namespace

const char* camera_overlay_association_kind_label(
    CameraOverlayAssociationKind kind) {
  switch (kind) {
    case CameraOverlayAssociationKind::FramePath:
      return "frame_path";
    case CameraOverlayAssociationKind::FrameIndex:
      return "frame_index";
    case CameraOverlayAssociationKind::Timestamp:
      return "timestamp_ns";
    default:
      return "none";
  }
}

CameraOverlayAssociationResult match_reprojection_view_to_observation(
    const CameraReprojectionViewSummary& view,
    const CameraTargetObservations&         observations) {
  CameraOverlayAssociationResult result;

  if (observations.frames.empty()) {
    result.warnings.push_back("no observation frames loaded");
    return result;
  }

  const std::string view_norm = normalize_path_key(view.frame_path);
  const std::string view_base = path_basename_key(view.frame_path);

  std::vector<std::size_t> exact_matches;
  std::vector<std::size_t> basename_matches;
  for (std::size_t i = 0; i < observations.frames.size(); ++i) {
    const auto& frame = observations.frames[i];
    const std::string frame_norm = normalize_path_key(frame.frame_path);
    if (!view_norm.empty() && frame_norm == view_norm) {
      exact_matches.push_back(i);
    }
    if (!view_base.empty() && path_basename_key(frame.frame_path) == view_base) {
      basename_matches.push_back(i);
    }
  }

  if (exact_matches.size() == 1) {
    set_unique_match(&result, CameraOverlayAssociationKind::FramePath,
                     exact_matches.front());
    return result;
  }
  if (exact_matches.size() > 1) {
    result.warnings.push_back("multiple exact normalized frame_path matches");
    return result;
  }

  if (basename_matches.size() == 1) {
    set_unique_match(&result, CameraOverlayAssociationKind::FramePath,
                     basename_matches.front());
    return result;
  }
  if (basename_matches.size() > 1) {
    std::vector<std::size_t> exact_among_basename;
    for (const std::size_t idx : basename_matches) {
      if (normalize_path_key(observations.frames[idx].frame_path) == view_norm) {
        exact_among_basename.push_back(idx);
      }
    }
    if (exact_among_basename.size() == 1) {
      set_unique_match(&result, CameraOverlayAssociationKind::FramePath,
                       exact_among_basename.front());
      return result;
    }
    result.warnings.push_back(
        "multiple basename frame_path matches; could not disambiguate");
    return result;
  }

  std::vector<std::size_t> index_matches;
  for (std::size_t i = 0; i < observations.frames.size(); ++i) {
    if (observations.frames[i].frame_index == view.view_index) {
      index_matches.push_back(i);
    }
  }
  if (index_matches.size() == 1) {
    set_unique_match(&result, CameraOverlayAssociationKind::FrameIndex,
                     index_matches.front());
    return result;
  }
  if (index_matches.size() > 1) {
    result.warnings.push_back("multiple frame_index matches");
    return result;
  }

  if (view.timestamp_ns) {
    std::vector<std::size_t> timestamp_matches;
    for (std::size_t i = 0; i < observations.frames.size(); ++i) {
      const auto& frame = observations.frames[i];
      if (frame.timestamp_ns &&
          *frame.timestamp_ns == *view.timestamp_ns) {
        timestamp_matches.push_back(i);
      }
    }
    if (timestamp_matches.size() == 1) {
      set_unique_match(&result, CameraOverlayAssociationKind::Timestamp,
                       timestamp_matches.front());
      return result;
    }
    if (timestamp_matches.size() > 1) {
      result.warnings.push_back("multiple timestamp_ns matches");
      return result;
    }
  }

  result.warnings.push_back("no matching observation frame");
  return result;
}

}  // namespace mscal::gui::workbench

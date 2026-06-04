// camera_residual_association.cpp — reprojection view ↔ residual view (M5v).

#include "workbench/camera_residual_association.hpp"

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
  std::string normalized =
      std::filesystem::path(path).lexically_normal().generic_string();
  for (char& c : normalized) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return normalized;
}

void set_unique_match(CameraResidualAssociationResult* result,
                      CameraResidualAssociationKind kind, std::size_t index) {
  result->kind                = kind;
  result->residual_view_index = index;
}

}  // namespace

const char* camera_residual_association_kind_label(
    CameraResidualAssociationKind kind) {
  switch (kind) {
    case CameraResidualAssociationKind::FramePath:
      return "frame_path";
    case CameraResidualAssociationKind::ViewIndex:
      return "view_index";
    case CameraResidualAssociationKind::Timestamp:
      return "timestamp_ns";
    default:
      return "none";
  }
}

CameraResidualAssociationResult match_reprojection_view_to_residual_view(
    const CameraReprojectionViewSummary& view,
    const CameraReprojectionResiduals&     residuals) {
  CameraResidualAssociationResult result;

  if (!camera_residuals_load_ok(residuals)) {
    result.warnings.push_back("residual artifact not loaded");
    return result;
  }
  if (residuals.views.empty()) {
    result.warnings.push_back("no residual views");
    return result;
  }

  const std::string view_norm = normalize_path_key(view.frame_path);
  const std::string view_base = path_basename_key(view.frame_path);

  std::vector<std::size_t> exact_matches;
  std::vector<std::size_t> basename_matches;
  for (std::size_t i = 0; i < residuals.views.size(); ++i) {
    const auto& rv = residuals.views[i];
    const std::string frame_norm = normalize_path_key(rv.frame_path);
    if (!view_norm.empty() && frame_norm == view_norm) {
      exact_matches.push_back(i);
    }
    if (!view_base.empty() && path_basename_key(rv.frame_path) == view_base) {
      basename_matches.push_back(i);
    }
  }

  if (exact_matches.size() == 1) {
    set_unique_match(&result, CameraResidualAssociationKind::FramePath,
                     exact_matches.front());
    return result;
  }
  if (exact_matches.size() > 1) {
    result.warnings.push_back("multiple exact normalized frame_path matches");
    return result;
  }

  if (basename_matches.size() == 1) {
    set_unique_match(&result, CameraResidualAssociationKind::FramePath,
                     basename_matches.front());
    return result;
  }
  if (basename_matches.size() > 1) {
    result.warnings.push_back(
        "multiple basename frame_path matches; could not disambiguate");
    return result;
  }

  std::vector<std::size_t> index_matches;
  for (std::size_t i = 0; i < residuals.views.size(); ++i) {
    if (residuals.views[i].view_index == view.view_index) {
      index_matches.push_back(i);
    }
  }
  if (index_matches.size() == 1) {
    set_unique_match(&result, CameraResidualAssociationKind::ViewIndex,
                     index_matches.front());
    return result;
  }
  if (index_matches.size() > 1) {
    result.warnings.push_back("multiple view_index matches");
    return result;
  }

  if (view.timestamp_ns) {
    std::vector<std::size_t> timestamp_matches;
    for (std::size_t i = 0; i < residuals.views.size(); ++i) {
      const auto& rv = residuals.views[i];
      if (rv.timestamp_ns && *rv.timestamp_ns == *view.timestamp_ns) {
        timestamp_matches.push_back(i);
      }
    }
    if (timestamp_matches.size() == 1) {
      set_unique_match(&result, CameraResidualAssociationKind::Timestamp,
                       timestamp_matches.front());
      return result;
    }
    if (timestamp_matches.size() > 1) {
      result.warnings.push_back("multiple timestamp_ns matches");
      return result;
    }
  }

  result.warnings.push_back("no matching residual view");
  return result;
}

}  // namespace mscal::gui::workbench

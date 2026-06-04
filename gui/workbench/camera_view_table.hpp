// camera_view_table.hpp — reprojection view table helpers (M5k).
#pragma once

#include "workbench/artifact_bundle_model.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class CameraViewSortColumn {
  ViewIndex,
  FramePath,
  PoseOk,
  PointCount,
  RmsePx,
  MeanErrorPx,
  MaxErrorPx,
};

enum class ViewRowHighlight {
  None,
  Warning,
  Severe,
};

struct CameraViewTableFilters {
  std::string              frame_path_contains;
  std::optional<double>    max_error_min;
  std::optional<double>    rmse_min;
  bool                     pose_fail_only{false};
};

/// Parse optional positive threshold; returns nullopt if empty or invalid.
std::optional<double> parse_optional_threshold(const char* text);

/// UI-only row highlight (does not affect calibration).
ViewRowHighlight reprojection_view_row_highlight(
    const CameraReprojectionViewSummary& view);

/// Indices of views matching all filters (AND).
std::vector<std::size_t> filtered_view_indices(
    const std::vector<CameraReprojectionViewSummary>& views,
    const CameraViewTableFilters& filters);

/// Sort indices in place; missing numerics sort last.
void sort_view_indices(const std::vector<CameraReprojectionViewSummary>& views,
                       std::vector<std::size_t>* indices,
                       CameraViewSortColumn column, bool ascending);

}  // namespace mscal::gui::workbench

// camera_view_table.cpp — reprojection view table helpers (M5k).

#include "workbench/camera_view_table.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>

namespace mscal::gui::workbench {
namespace {

bool icontains(const std::string& haystack, const std::string& needle) {
  if (needle.empty()) {
    return true;
  }
  auto lower = [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  };
  for (std::size_t i = 0; i + needle.size() <= haystack.size(); ++i) {
    bool match = true;
    for (std::size_t j = 0; j < needle.size(); ++j) {
      if (lower(static_cast<unsigned char>(haystack[i + j])) !=
          lower(static_cast<unsigned char>(needle[j]))) {
        match = false;
        break;
      }
    }
    if (match) {
      return true;
    }
  }
  return false;
}

template <typename KeyFn>
void sort_indices_impl(std::vector<std::size_t>* indices, KeyFn key_fn,
                       bool ascending) {
  std::sort(indices->begin(), indices->end(),
            [&](std::size_t a, std::size_t b) {
              const auto ka = key_fn(a);
              const auto kb = key_fn(b);
              if (ka < kb) {
                return ascending;
              }
              if (kb < ka) {
                return !ascending;
              }
              return a < b;
            });
}

}  // namespace

std::optional<double> parse_optional_threshold(const char* text) {
  if (!text || text[0] == '\0') {
    return std::nullopt;
  }
  char* end = nullptr;
  const double v = std::strtod(text, &end);
  if (end == text || !std::isfinite(v)) {
    return std::nullopt;
  }
  while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }
  if (*end != '\0') {
    return std::nullopt;
  }
  return v;
}

ViewRowHighlight reprojection_view_row_highlight(
    const CameraReprojectionViewSummary& view) {
  if (view.has_max_error_px && view.max_error_px > 5.0) {
    return ViewRowHighlight::Severe;
  }
  if (view.has_max_error_px && view.max_error_px > 3.0) {
    return ViewRowHighlight::Warning;
  }
  if (view.has_rmse_px && view.rmse_px > 2.0) {
    return ViewRowHighlight::Warning;
  }
  return ViewRowHighlight::None;
}

std::vector<std::size_t> filtered_view_indices(
    const std::vector<CameraReprojectionViewSummary>& views,
    const CameraViewTableFilters& filters) {
  std::vector<std::size_t> out;
  out.reserve(views.size());
  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto& v = views[i];
    if (!filters.frame_path_contains.empty() &&
        !icontains(v.frame_path, filters.frame_path_contains)) {
      continue;
    }
    if (filters.max_error_min) {
      if (!v.has_max_error_px || v.max_error_px < *filters.max_error_min) {
        continue;
      }
    }
    if (filters.rmse_min) {
      if (!v.has_rmse_px || v.rmse_px < *filters.rmse_min) {
        continue;
      }
    }
    if (filters.pose_fail_only) {
      if (!v.has_pose_ok || v.pose_ok) {
        continue;
      }
    }
    out.push_back(i);
  }
  return out;
}

void sort_view_indices(const std::vector<CameraReprojectionViewSummary>& views,
                       std::vector<std::size_t>* indices,
                       CameraViewSortColumn column, bool ascending) {
  if (!indices) {
    return;
  }
  const auto view_at = [&](std::size_t idx) -> const CameraReprojectionViewSummary& {
    return views[idx];
  };

  switch (column) {
    case CameraViewSortColumn::ViewIndex:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::size_t { return view_at(idx).view_index; },
          ascending);
      break;
    case CameraViewSortColumn::FramePath:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, std::string> {
            const auto& v = view_at(idx);
            return {v.frame_path.empty() ? 1 : 0, v.frame_path};
          },
          ascending);
      break;
    case CameraViewSortColumn::PoseOk:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, int> {
            const auto& v = view_at(idx);
            return {v.has_pose_ok ? 0 : 1, v.has_pose_ok ? (v.pose_ok ? 1 : 0) : -1};
          },
          ascending);
      break;
    case CameraViewSortColumn::PointCount:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, double> {
            const auto& v = view_at(idx);
            return {v.has_point_count ? 0 : 1,
                    v.has_point_count ? static_cast<double>(v.point_count) : -1.0};
          },
          ascending);
      break;
    case CameraViewSortColumn::RmsePx:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, double> {
            const auto& v = view_at(idx);
            return {v.has_rmse_px ? 0 : 1, v.has_rmse_px ? v.rmse_px : -1.0};
          },
          ascending);
      break;
    case CameraViewSortColumn::MeanErrorPx:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, double> {
            const auto& v = view_at(idx);
            return {v.has_mean_error_px ? 0 : 1,
                    v.has_mean_error_px ? v.mean_error_px : -1.0};
          },
          ascending);
      break;
    case CameraViewSortColumn::MaxErrorPx:
      sort_indices_impl(
          indices,
          [&](std::size_t idx) -> std::pair<int, double> {
            const auto& v = view_at(idx);
            return {v.has_max_error_px ? 0 : 1,
                    v.has_max_error_px ? v.max_error_px : -1.0};
          },
          ascending);
      break;
  }
}

}  // namespace mscal::gui::workbench

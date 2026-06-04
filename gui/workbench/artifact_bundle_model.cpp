// artifact_bundle_model.cpp — GUI artifact model helpers (M5h).

#include "workbench/artifact_bundle_model.hpp"

#include <algorithm>

namespace mscal::gui::workbench {

std::vector<CameraReprojectionViewSummary> top_views_by_max_error(
    const std::vector<CameraReprojectionViewSummary>& views, std::size_t n) {
  std::vector<CameraReprojectionViewSummary> sorted = views;
  std::sort(sorted.begin(), sorted.end(),
            [](const CameraReprojectionViewSummary& a,
               const CameraReprojectionViewSummary& b) {
              const double am =
                  a.has_max_error_px ? a.max_error_px : -1.0;
              const double bm =
                  b.has_max_error_px ? b.max_error_px : -1.0;
              return am > bm;
            });
  if (sorted.size() > n) {
    sorted.resize(n);
  }
  return sorted;
}

}  // namespace mscal::gui::workbench

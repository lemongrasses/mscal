// artifact_load_ux.cpp — artifact load UX helpers (M5l).

#include "workbench/artifact_load_ux.hpp"

#include <algorithm>

namespace mscal::gui::workbench {

void SessionRecentPaths::push(const std::string& path) {
  if (path.empty()) {
    return;
  }
  auto it = std::find(paths_.begin(), paths_.end(), path);
  if (it != paths_.end()) {
    paths_.erase(it);
  }
  paths_.insert(paths_.begin(), path);
  if (paths_.size() > kMaxSessionRecentPaths) {
    paths_.resize(kMaxSessionRecentPaths);
  }
}

const char* camera_bundle_expected_files_hint() {
  return "camera-calibrate: artifacts.yaml, result.yaml, quality.yaml, "
         "reprojection_report.yaml (optional: reprojection_residuals.yaml, "
         "calibration_report.md)";
}

const char* imu_bundle_expected_files_hint() {
  return "imu-calibrate: artifacts.yaml, result.yaml, quality.yaml, "
         "diagnostics.yaml, allan_curve.csv, allan_noise_summary.csv";
}

}  // namespace mscal::gui::workbench

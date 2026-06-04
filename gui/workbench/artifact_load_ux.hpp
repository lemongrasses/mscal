// artifact_load_ux.hpp — artifact load UX helpers (M5l).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

constexpr std::size_t kMaxSessionRecentPaths = 5;

constexpr const char* kCameraArtifactSamplePath =
    "examples/artifacts/camera_calibrate_minimal";
constexpr const char* kImuArtifactSamplePath =
    "examples/artifacts/imu_calibrate_minimal";
constexpr const char* kSampleGuiSessionPath =
    "examples/sessions/camera_review_minimal.mscal-session.yaml";

/// In-memory recent paths for the current GUI session (not persisted).
class SessionRecentPaths {
 public:
  void push(const std::string& path);
  const std::vector<std::string>& paths() const { return paths_; }

 private:
  std::vector<std::string> paths_;
};

const char* camera_bundle_expected_files_hint();
const char* imu_bundle_expected_files_hint();

}  // namespace mscal::gui::workbench

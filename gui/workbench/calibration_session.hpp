// calibration_session.hpp — M6h1 session shell types for the calibration workbench.
#pragma once

#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class CalibrationWorkflowMode {
  Home,
  CameraCalibration,
  ImuCalibration,
  ArtifactReview,
  ReportsExport,
};

enum class CalibrationType {
  None,
  CameraIntrinsics,
  ImuAllan,
  CameraImu,
  Stereo,
};

enum class WorkflowStageStatus {
  NotStarted,
  Ready,
  InProgress,
  Complete,
  Blocked,
};

// Lightweight in-memory calibration session. No file persistence in M6h1.
struct CalibrationSession {
  std::string             session_name;
  CalibrationType         calibration_type{CalibrationType::None};
  CalibrationWorkflowMode active_mode{CalibrationWorkflowMode::Home};
  std::string             sensor_id;
  std::string             session_root;
  std::string             output_dir;
  std::vector<std::string> artifact_bundle_paths;
  std::vector<std::string> warnings;
};

}  // namespace mscal::gui::workbench

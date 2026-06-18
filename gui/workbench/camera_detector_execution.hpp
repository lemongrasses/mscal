// camera_detector_execution.hpp — M6h4a GUI detector execution hook.
//
// Provides a synchronous detect-targets-debug execution panel for the Camera
// Calibration workflow. The GUI constructs a safe command line from the loaded
// data source and runs mscal-cli, capturing stdout/stderr.
//
// This is a blocking prototype. The GUI freezes while detection runs.
// Async progress is deferred to a future wave.
#pragma once

#include <string>

namespace mscal::gui::workbench {

enum class CameraDetectorRunStatus {
  Idle,
  Ready,
  Running,
  Succeeded,
  Failed,
};

struct CameraDetectorExecutionState {
  std::string detector              = "opencv_checkerboard";
  std::string target_config_path;
  std::string output_dir;
  std::string checkerboard_profile  = "robust";
  bool        auto_load_observations = true;

  CameraDetectorRunStatus status = CameraDetectorRunStatus::Idle;
  int         exit_code          = -1;
  std::string command_line;
  std::string stdout_text;
  std::string stderr_text;
  std::string status_message;
  std::string error_message;
  std::string generated_observations_path;
};

// Draw the Target Detection UI section in Camera Calibration mode.
// dataset_loaded: whether a camera dataset is currently loaded.
// Call after the Data Source section, before the Target Observations section.
void draw_camera_detector_section(bool dataset_loaded);

// Return a pointer to the current detector execution state (read-only).
// Used by docs tests to confirm state fields are used.
const CameraDetectorExecutionState* get_detector_execution_state();

}  // namespace mscal::gui::workbench

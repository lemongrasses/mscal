// camera_calibration_run.hpp — M6h5 GUI camera calibration run integration.
//
// Provides synchronous select-target-observations + camera-calibrate execution
// for the Camera Calibration workflow. Input observations and camera-config
// come from the loaded panel state and shared CameraWorkflowConfigState.
//
// On successful calibration, the generated artifacts.yaml is optionally
// auto-loaded into Existing Artifact Review mode.
//
// This is a blocking prototype. The GUI freezes while the CLI runs.
// Async progress is deferred to a future wave.
#pragma once

#include <string>

namespace mscal::gui::workbench {

enum class CameraCalibrationRunStatus {
  Idle,
  Ready,
  RunningSelection,
  RunningCalibration,
  Succeeded,
  Failed,
};

struct CameraCalibrationRunState {
  std::string input_observations_path;

  int         max_views          = 100;
  std::string selection_strategy = "uniform_by_observation_order";

  std::string selection_output_dir;
  std::string selected_observations_path;

  std::string calibration_output_dir;
  std::string generated_artifacts_path;

  std::string solver       = "opencv_pinhole";
  std::string camera_model = "pinhole";
  std::string profile      = "default";

  bool auto_load_artifacts = true;

  CameraCalibrationRunStatus status = CameraCalibrationRunStatus::Idle;
  int selection_exit_code           = -1;
  int calibration_exit_code         = -1;

  std::string selection_command_line;
  std::string calibration_command_line;

  std::string selection_stdout_text;
  std::string selection_stderr_text;
  std::string calibration_stdout_text;
  std::string calibration_stderr_text;

  std::string status_message;
  std::string error_message;
};

// Draw the Calibration Run UI section (call after Coverage Guidance).
// Reads observations path and camera-config from loaded panel state.
void draw_camera_calibration_run_section();

// Return a read-only pointer to the current calibration run state.
const CameraCalibrationRunState* get_calibration_run_state();

// Headless smoke: run select-target-observations then camera-calibrate.
// No display required. All args must be non-null non-empty paths.
struct CalibrationRunSmokeResult {
  bool        ok{false};
  int         selection_exit_code{-1};
  int         calibration_exit_code{-1};
  bool        artifacts_exist{false};
  std::string artifacts_path;
  std::string error;
};

CalibrationRunSmokeResult smoke_run_calibration(
    const char* input_observations,
    const char* camera_config,
    const char* selection_output_dir,
    const char* calibration_output_dir);

}  // namespace mscal::gui::workbench

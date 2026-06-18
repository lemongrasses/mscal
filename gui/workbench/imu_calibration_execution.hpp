// imu_calibration_execution.hpp — IMU calibration execution hook (M6i4).
//
// Synchronous blocking prototype: the GUI freezes while imu-calibrate runs.
// Async progress is deferred to a future wave.
#pragma once

#include <string>

namespace mscal::gui::workbench {

enum class ImuCalibrationRunStatus {
  Idle,
  Running,
  Succeeded,
  Failed,
};

struct ImuCalibrationExecutionState {
  // Inputs — char buffers for ImGui InputText.
  char imu_input_path_input[512]  = {};
  char imu_format_input[32]       = "auto";
  char sensor_id_input[64]        = "imu0";
  char output_dir_input[512]      = {};
  char run_id_input[64]           = "gui_imu_calibration";
  char profile_input[64]          = "default";

  bool auto_load_allan_artifacts = true;

  ImuCalibrationRunStatus status = ImuCalibrationRunStatus::Idle;
  int exit_code = -1;

  std::string command_line;
  std::string stdout_text;
  std::string stderr_text;

  // Populated after a successful run.
  std::string generated_artifact_dir;
  std::string generated_allan_curve_path;
  std::string generated_noise_summary_path;

  std::string status_message;
  std::string error_message;
};

// Draw the IMU Calibration Run UI section (no Begin/End — call from panel).
// Pre-fills imu_input_path from the currently loaded ImuRawPreviewState.
void draw_imu_calibration_execution_section();

const ImuCalibrationExecutionState* get_imu_calibration_execution_state();

// ---------------------------------------------------------------------------
// Headless smoke
// ---------------------------------------------------------------------------

struct ImuCalibrateSmokeResult {
  bool        ok                = false;
  int         exit_code         = -1;
  bool        allan_curve_exists = false;
  std::string artifact_dir;
  std::string error;
};

ImuCalibrateSmokeResult smoke_run_imu_calibrate(
    const char* imu_input,
    const char* output_dir,
    const char* sensor_id,
    const char* profile);

}  // namespace mscal::gui::workbench

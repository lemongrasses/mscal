// imu_allan_curve_preview.hpp — IMU Allan curve review panel (M6i3).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

// ---------------------------------------------------------------------------
// Data model
// ---------------------------------------------------------------------------

struct ImuAllanCurveSample {
  double tau_s   = 0.0;
  double gyro_x  = 0.0;  // rad/s (Allan deviation at tau)
  double gyro_y  = 0.0;
  double gyro_z  = 0.0;
  double accel_x = 0.0;  // m/s² (Allan deviation at tau)
  double accel_y = 0.0;
  double accel_z = 0.0;
};

struct ImuNoiseSummaryValue {
  std::string name;   // "noise density" / "random walk" / "bias instability"
  std::string axis;   // "gyro x" / "gyro y" / "gyro z" / "accel x" / "accel y" / "accel z"
  double      value = 0.0;
  std::string unit;
  bool        valid = false;
};

struct ImuAllanCurvePreviewState {
  // Inputs.
  char artifact_dir_input[512]      = {};
  char allan_curve_path_input[512]  = {};
  char noise_summary_path_input[512] = {};

  bool        loaded = false;
  std::string status_message;
  std::string error_message;
  std::string load_warnings;  // non-fatal advisory (e.g., missing summary)

  std::vector<ImuAllanCurveSample>  curves;
  std::vector<ImuNoiseSummaryValue> noise_summary;

  std::string curve_unit_gyro;   // "rad/s"
  std::string curve_unit_accel;  // "m/s²"

  std::size_t row_count = 0;
  double      min_tau_s = 0.0;
  double      max_tau_s = 0.0;
};

// ---------------------------------------------------------------------------
// Panel API — called inside draw_imu_raw_preview_panel() (no Begin/End).
// ---------------------------------------------------------------------------

void draw_imu_allan_curve_preview_panel();

// M6j5 split renderers for the two-column IMU page layout:
// loader controls (left column) and plots/noise review (right column).
void draw_imu_allan_artifact_source_section();
void draw_imu_allan_review_sections();

const ImuAllanCurvePreviewState* get_imu_allan_curve_preview_state();

// Called by imu_calibration_execution after a successful imu-calibrate run.
// Fills artifact_dir input, clears sub-path overrides, and triggers a load.
// Returns true if the load succeeded.
bool trigger_imu_allan_load_from_dir(const std::string& artifact_dir);

// ---------------------------------------------------------------------------
// Headless smoke
// ---------------------------------------------------------------------------

struct ImuAllanSmokeResult {
  bool        ok                  = false;
  std::size_t row_count           = 0;
  double      min_tau_s           = 0.0;
  double      max_tau_s           = 0.0;
  std::size_t noise_summary_count = 0;
  std::string error;
};

ImuAllanSmokeResult smoke_load_imu_allan(const char* artifact_dir);

}  // namespace mscal::gui::workbench

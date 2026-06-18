// imu_raw_preview.hpp — IMU raw six-axis preview panel (M6i2).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

// ---------------------------------------------------------------------------
// Data model
// ---------------------------------------------------------------------------

struct ImuDataSourceConfig {
  std::string path;
  std::string sensor_id = "imu0";
  std::string format    = "auto";
};

struct ImuSamplePreview {
  double t_s  = 0.0;
  double gx   = 0.0;  // rad/s
  double gy   = 0.0;
  double gz   = 0.0;
  double ax   = 0.0;  // m/s²
  double ay   = 0.0;
  double az   = 0.0;
};

struct ImuRawPreviewState {
  // Inputs.
  char path_input[512]      = {};
  char sensor_id_input[64]  = "imu0";
  char format_input[32]     = "auto";

  // Loaded data — full resolution.
  std::vector<ImuSamplePreview> samples;
  // Loaded data — downsampled for rendering (≤ kDisplayMax samples).
  std::vector<ImuSamplePreview> display_samples;

  bool        loaded    = false;
  std::string status_message;
  std::string error_message;

  // Summary statistics.
  std::size_t row_count                 = 0;
  double      start_time_s              = 0.0;
  double      end_time_s                = 0.0;
  double      duration_s                = 0.0;
  double      median_dt_s               = 0.0;
  double      sample_rate_hz            = 0.0;
  bool        timestamps_monotonic      = true;
  std::size_t gap_count                 = 0;
  std::size_t duplicate_timestamp_count = 0;
  std::size_t nonfinite_sample_count    = 0;

  std::string gyro_unit;   // "rad/s"
  std::string accel_unit;  // "m/s²"
};

// ---------------------------------------------------------------------------
// Panel API
// ---------------------------------------------------------------------------

void draw_imu_raw_preview_panel();

const ImuRawPreviewState* get_imu_raw_preview_state();

// ---------------------------------------------------------------------------
// Headless smoke
// ---------------------------------------------------------------------------

struct ImuLoadSmokeResult {
  bool        ok          = false;
  std::size_t row_count   = 0;
  double      duration_s  = 0.0;
  double      sample_rate_hz = 0.0;
  std::size_t gap_count   = 0;
  std::size_t duplicate_timestamp_count = 0;
  std::size_t nonfinite_sample_count    = 0;
  std::string error;
};

ImuLoadSmokeResult smoke_load_imu(const char* path, const char* format);

}  // namespace mscal::gui::workbench

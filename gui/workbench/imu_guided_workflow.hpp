#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct GuidedImuColumnMapping {
  std::string timestamp{"t"};
  std::string gyro_x{"wx"};
  std::string gyro_y{"wy"};
  std::string gyro_z{"wz"};
  std::string accel_x{"ax"};
  std::string accel_y{"ay"};
  std::string accel_z{"az"};
};

struct GuidedImuWorkflowState {
  bool        guided_mode{true};
  bool        show_advanced{false};
  std::string session_name{"imu-calibration"};
  std::string raw_csv_path;
  std::string sensor_id{"imu0"};
  GuidedImuColumnMapping columns;
  std::string timestamp_unit{"auto"};
  std::string gyro_unit{"rad/s"};
  std::string accel_unit{"m/s2"};
  bool        manual_sample_rate{false};
  double      sample_rate_hz{0.0};
  bool        use_calibration_output_override{false};
  std::string calibration_output_override;
  std::string imported_artifact_dir;
  std::string format{"csv"};
  std::string profile{"default"};
  std::string run_id{"gui_imu_calibration"};
  // "csv" | "live_imu" | "serial_imu" (M8e, M8g).
  std::string data_source_type{"csv"};
  // M8e: deterministic fake-source test profile - "normal" | "disconnect" |
  // "overflow". Never a real device; see imu_live_capture.hpp.
  std::string live_imu_fake_profile{"normal"};
  // M8g: configured device for the real serial (UART) live IMU backend -- a
  // serial port path (optionally "@<baud>") or a fixture file path; see
  // imu_serial_live_capture.hpp.
  std::string serial_live_imu_device{"/dev/ttyACM0"};
};

struct GuidedImuInspection {
  bool                     ok{false};
  char                     delimiter{','};
  std::vector<std::string> headers;
  GuidedImuColumnMapping   suggestions;
  std::string              inferred_timestamp_unit;
  double                   inferred_sample_rate_hz{0.0};
  std::size_t              sample_count{0};
  std::vector<std::string> errors;
};

struct ManagedImuWorkspace {
  std::filesystem::path root;
  std::filesystem::path imu;
  std::filesystem::path normalized_input;
  std::filesystem::path calibration;
  std::filesystem::path reports;
  // M8e: live-IMU recording workspace (…/imu/recording).
  std::filesystem::path recording;
};

struct GuidedImuPreparation {
  bool                ok{false};
  ManagedImuWorkspace workspace;
  std::string         input_path;
  std::string         output_dir;
  double              effective_sample_rate_hz{0.0};
  bool                generated_input{false};
  std::string         error;
};

ManagedImuWorkspace managed_imu_workspace(const std::string& session_name);
GuidedImuInspection inspect_guided_imu_csv(
    const GuidedImuWorkflowState& state);
GuidedImuPreparation prepare_guided_imu_workspace(
    const GuidedImuWorkflowState& state);

}  // namespace mscal::gui::workbench

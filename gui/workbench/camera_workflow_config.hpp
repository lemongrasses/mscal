// camera_workflow_config.hpp — M6h4b camera-config / target-config picker.
//
// Manages the shared Sensor / Target Config state for the Camera Calibration
// workflow. Infers sensor.yaml and nearby target-config YAML candidates from
// the loaded data source path.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "workbench/camera_guided_workflow.hpp"

namespace mscal::gui::workbench {

// Shared GUI config state — one instance per session.
// The detector execution panel and future calibration run panel both read from
// this state to obtain target_config_path and camera_config_path.
struct CameraWorkflowConfigState {
  std::string target_config_path;
  std::string camera_config_path;

  bool        target_config_exists{false};
  bool        camera_config_exists{false};

  std::string target_config_status;
  std::string camera_config_status;

  std::vector<std::string> candidate_target_configs;
  std::vector<std::string> candidate_camera_configs;
};

// Draw the Sensor / Target Config section (call before Target Detection).
// dataset_loaded: whether a camera dataset is currently loaded.
void draw_camera_workflow_config_section(bool dataset_loaded);

// Draw default structured Target and Camera configuration plus workspace
// summary. File-driven controls remain in the collapsed advanced section.
void draw_guided_camera_config_section(bool dataset_loaded);

GuidedCameraWorkflowState* get_guided_camera_workflow();
void set_guided_camera_image_dimensions(int width, int height);
GuidedPreparationResult prepare_camera_workflow_configuration();

// Refresh config candidates from the currently loaded data source path.
// Safe to call after every dataset scan; no-op if path is empty.
void refresh_config_candidates();

// Return read-only pointer to the shared config state.
// Detector and calibration run panels use this to get target/camera config paths.
const CameraWorkflowConfigState* get_camera_workflow_config();

// Smoke: refresh candidates for the given data source path and report findings.
struct ConfigCandidateSmokeResult {
  bool        ok{false};
  bool        sensor_yaml_found{false};
  std::size_t target_config_count{0};
  bool        camera_config_auto_selected{false};
  std::string status;
  std::string error;
};
ConfigCandidateSmokeResult smoke_refresh_config_candidates(
    const char* path, const char* format);

}  // namespace mscal::gui::workbench

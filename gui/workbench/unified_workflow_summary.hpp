// unified_workflow_summary.hpp — unified Camera + IMU workflow summary (M6j1).
//
// Replaces the Reports / Export placeholder with a real panel that reads
// from the current camera and IMU calibration run states, shows artifact
// summaries side by side, and exports a lightweight manifest + Markdown.
#pragma once

#include <string>

namespace mscal::gui::workbench {

struct UnifiedArtifactSummary {
  std::string artifact_path;
  std::string calibration_type;
  std::string sensor_id;
  std::string report_path;
  std::string status_message;
  bool        available = false;
};

struct UnifiedWorkflowSummaryState {
  UnifiedArtifactSummary camera;
  UnifiedArtifactSummary imu;

  std::string export_output_dir;
  std::string generated_manifest_path;
  std::string generated_markdown_report_path;

  std::string status_message;
  std::string error_message;
};

// Draw the Reports / Export panel (full ImGui window with Begin/End).
void draw_unified_workflow_summary_panel();

// ---------------------------------------------------------------------------
// Headless smoke
// ---------------------------------------------------------------------------

struct UnifiedExportSmokeResult {
  bool        ok                    = false;
  bool        manifest_written      = false;
  bool        markdown_written      = false;
  std::string manifest_path;
  std::string markdown_path;
  std::string error;
};

// Load camera artifact path (or ""), IMU artifact dir (or ""), create
// export_dir, write manifest + markdown, return result.
// Triggered by --smoke-exit-after-unified-export in mscal-gui.
UnifiedExportSmokeResult smoke_run_unified_export(
    const char* camera_artifact_path,
    const char* imu_artifact_dir,
    const char* export_dir);

}  // namespace mscal::gui::workbench

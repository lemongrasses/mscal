// camera_data_source_panel.hpp — M6h2 camera data source selector and image preview.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class CameraDataSourceType {
  None,
  ImageFolder,
  EurocCamera,
};

struct CameraDataSourceConfig {
  CameraDataSourceType type{CameraDataSourceType::None};
  std::string          root_path;
  std::string          sensor_id{"cam0"};
};

struct CameraFramePreview {
  std::size_t index{0};
  std::string path;
  double      timestamp_s{0.0};
  bool        has_timestamp{false};
};

struct CameraDatasetPreviewState {
  CameraDataSourceConfig          source;
  std::vector<CameraFramePreview> frames;
  std::string                     status_message;
  std::string                     error_message;
  std::size_t                     selected_index{0};
  bool                            loaded{false};
};

/// Draw the Camera Calibration panel (Data Source, Dataset Summary, Image Preview,
/// Next Steps). Call once per render frame while in CameraCalibration mode.
void draw_camera_data_source_panel();

/// Headless camera dataset scan for --smoke-exit-after-camera-load.
/// No display required. Returns false on failure and writes the error to stderr.
struct CameraDatasetScanResult {
  bool        ok{false};
  std::size_t frame_count{0};
  std::string adapter_name;
  std::string error;
};

CameraDatasetScanResult smoke_scan_camera_dataset(const char* path,
                                                  const char* format);

/// Read-only snapshot of the currently loaded data source configuration.
/// Used by the detector execution panel to build the detect-targets-debug command.
struct CameraDataSourceInfo {
  std::string images_path;
  std::string image_format;  // "image_folder" | "euroc_camera" | "auto"
  std::string sensor_id;
  bool        loaded{false};
};

CameraDataSourceInfo get_camera_data_source_info();

void apply_guided_camera_data_source(const std::string& source_type,
                                     const std::string& path);
bool preload_guided_camera_data_source(const std::string& source_type,
                                       const std::string& path);

// M8e: preset the source-type combo ("image_folder" | "euroc_camera" |
// "live_camera") for interactive/screenshot runs, without scanning a
// dataset. Used by --guided-camera-source-type.
void apply_guided_camera_source_type(const std::string& source_type);

}  // namespace mscal::gui::workbench

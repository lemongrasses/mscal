#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

enum class GuidedTargetType { Checkerboard, AprilGrid };
enum class GuidedConfigurationSource { Generated, Imported };

struct GuidedTargetConfiguration {
  GuidedTargetType type{GuidedTargetType::Checkerboard};
  int               rows{7};
  int               columns{10};
  double            square_size_m{0.04};
  std::string       tag_family{"tag36h11"};
  double            tag_size_m{0.088};
  double            tag_spacing{0.3};
};

struct GuidedCameraConfiguration {
  std::string sensor_id{"cam0"};
  std::string camera_model{"pinhole"};
  std::string distortion_model{"radtan"};
  int         image_width{0};
  int         image_height{0};
};

struct ManagedCameraWorkspace {
  std::filesystem::path root;
  std::filesystem::path generated;
  std::filesystem::path target_config;
  std::filesystem::path camera_config;
  std::filesystem::path detect;
  std::filesystem::path selected;
  std::filesystem::path calibration;
  std::filesystem::path reports;
  // M8e: live-Camera recording workspace (…/camera/recording).
  std::filesystem::path recording;
};

struct GuidedCameraWorkflowState {
  bool                       guided_mode{true};
  bool                       show_advanced{false};
  std::string                session_name{"camera-calibration"};
  // "image_folder" | "euroc_camera" | "live_camera" | "live_camera_opencv"
  // (M8e / M8f).
  std::string                data_source_type{"image_folder"};
  std::string                raw_dataset_path;
  GuidedTargetConfiguration  target;
  GuidedCameraConfiguration  camera;
  GuidedConfigurationSource  configuration_source{
      GuidedConfigurationSource::Generated};
  std::string imported_target_config;
  std::string imported_camera_config;
  // M8e: deterministic fake-source test profile - "normal" | "disconnect" |
  // "overflow". Never a real device; see camera_live_capture.hpp.
  std::string live_camera_fake_profile{"normal"};
  // M8f: OpenCV VideoCapture device selector -- a decimal camera index
  // (e.g. "0") or a video file/image-sequence path. Never a discovery
  // list; see camera_opencv_live_capture.hpp.
  std::string opencv_live_camera_device{"0"};
  // M8h: Basler pylon device selector -- "" (first device), a decimal index,
  // a serial number, or "camemu://N" for the pylon emulator. See
  // camera_basler_pylon_live_capture.hpp.
  std::string basler_live_camera_device{"0"};
};

struct GuidedValidationResult {
  bool                     ok{false};
  std::vector<std::string> errors;
};

struct GuidedPreparationResult {
  bool                   ok{false};
  ManagedCameraWorkspace workspace;
  std::string            target_config_path;
  std::string            camera_config_path;
  std::string            error;
};

std::filesystem::path managed_session_root(const std::string& session_name);
ManagedCameraWorkspace managed_camera_workspace(const std::string& session_name);
GuidedValidationResult validate_guided_target(
    const GuidedTargetConfiguration& config);
GuidedValidationResult validate_guided_camera(
    const GuidedCameraConfiguration& config);
GuidedValidationResult validate_guided_configuration_choice(
    const GuidedCameraWorkflowState& state);
std::string serialize_guided_target_yaml(
    const GuidedTargetConfiguration& config);
std::string serialize_guided_camera_yaml(
    const GuidedCameraConfiguration& config);
GuidedPreparationResult prepare_guided_workspace(
    const GuidedCameraWorkflowState& state);
bool discover_first_image_dimensions(const std::vector<std::string>& image_paths,
                                     int* width, int* height,
                                     std::string* error = nullptr);

}  // namespace mscal::gui::workbench

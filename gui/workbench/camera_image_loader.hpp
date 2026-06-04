// camera_image_loader.hpp — GUI camera image path resolve + load (M5o).
#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct ImageDirectoryState {
  std::filesystem::path    directory;
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

struct ResolvedCameraImagePath {
  bool                     ok{false};
  std::filesystem::path    path;
  std::string              match_kind;  // relative | basename | absolute
  std::vector<std::string> attempted;
  std::string              error;
};

struct LoadedCameraImage {
  std::filesystem::path path;
  int                   width{0};
  int                   height{0};
  int                   channels{0};
  unsigned int          texture_id{0};
  bool                  texture_valid{false};
  std::string           error;
};

ResolvedCameraImagePath resolve_camera_image_path(
    const std::filesystem::path& image_dir,
    const std::string&           frame_path);

LoadedCameraImage load_camera_image_to_texture(
    const std::filesystem::path& image_dir,
    const std::string&           frame_path);

void release_camera_image_texture(LoadedCameraImage& image);

}  // namespace mscal::gui::workbench

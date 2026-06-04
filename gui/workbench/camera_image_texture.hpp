// camera_image_texture.hpp — OpenGL RGBA texture upload for GUI images (M5o).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct CameraImageTextureUpload {
  unsigned int texture_id{0};
  bool         valid{false};
  std::string  error;
};

CameraImageTextureUpload upload_rgba_texture(int width, int height,
                                             const std::vector<std::uint8_t>& rgba);

void destroy_texture(unsigned int texture_id);

}  // namespace mscal::gui::workbench

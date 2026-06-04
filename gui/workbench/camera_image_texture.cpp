// camera_image_texture.cpp — OpenGL RGBA texture upload (M5o).

#include "workbench/camera_image_texture.hpp"

#include <GL/gl.h>

namespace mscal::gui::workbench {

CameraImageTextureUpload upload_rgba_texture(
    int width, int height, const std::vector<std::uint8_t>& rgba) {
  CameraImageTextureUpload out;
  if (width <= 0 || height <= 0) {
    out.error = "invalid image dimensions";
    return out;
  }
  const std::size_t expected =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
  if (rgba.size() != expected) {
    out.error = "RGBA buffer size mismatch";
    return out;
  }

  unsigned int tex = 0;
  glGenTextures(1, &tex);
  if (tex == 0) {
    out.error = "glGenTextures failed";
    return out;
  }

  glBindTexture(GL_TEXTURE_2D, tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA,
               GL_UNSIGNED_BYTE, rgba.data());
  glBindTexture(GL_TEXTURE_2D, 0);

  out.texture_id = tex;
  out.valid      = true;
  return out;
}

void destroy_texture(unsigned int texture_id) {
  if (texture_id != 0) {
    glDeleteTextures(1, &texture_id);
  }
}

}  // namespace mscal::gui::workbench

// ImageRef — *locator* for an image on disk.
//
// ImageRef intentionally does NOT carry pixel data; it only tells callers
// where to find the file and what its declared dimensions/format are.
// Adapters and detectors use ImageRef to locate the image and then load
// the pixels into an ImageBuffer (mscal/sensors/image_buffer.hpp). This
// keeps cv::Mat (and any other third-party image type) out of every
// mscal_core public header.

#pragma once

#include <string>
#include <string_view>

namespace mscal {

enum class ImageFormat {
  Unknown,
  Png,
  Jpeg,
  Bmp,
  Tiff,
};

constexpr std::string_view image_format_name(ImageFormat f) noexcept {
  switch (f) {
    case ImageFormat::Unknown: return "unknown";
    case ImageFormat::Png:     return "png";
    case ImageFormat::Jpeg:    return "jpeg";
    case ImageFormat::Bmp:     return "bmp";
    case ImageFormat::Tiff:    return "tiff";
  }
  return "unknown";
}

struct ImageRef {
  std::string path;
  ImageFormat format{ImageFormat::Unknown};
  int         width{0};
  int         height{0};

  bool empty() const noexcept { return path.empty(); }
};

}  // namespace mscal

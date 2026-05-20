// ImageBuffer / ImageView / PixelFormat — transport-neutral image surface.
//
// ImageBuffer owns the pixels; ImageView is a non-owning slice that
// references either an ImageBuffer or any other memory layout. Detectors
// and backends take ImageView, never cv::Mat / image_u8_t / file paths.
// Adapters (e.g. adapters/image_filesystem) materialize an ImageBuffer
// from an ImageRef using whatever image library they prefer.
//
// Public dependencies: standard library only.

#pragma once

#include <cstdint>
#include <cstddef>
#include <string_view>
#include <vector>

namespace mscal {

enum class PixelFormat {
  Unknown,
  Gray8,
  Bgr8,
  Rgb8,
  Bgra8,
  Rgba8,
};

constexpr int bytes_per_pixel(PixelFormat f) noexcept {
  switch (f) {
    case PixelFormat::Unknown: return 0;
    case PixelFormat::Gray8:   return 1;
    case PixelFormat::Bgr8:    return 3;
    case PixelFormat::Rgb8:    return 3;
    case PixelFormat::Bgra8:   return 4;
    case PixelFormat::Rgba8:   return 4;
  }
  return 0;
}

constexpr std::string_view pixel_format_name(PixelFormat f) noexcept {
  switch (f) {
    case PixelFormat::Unknown: return "unknown";
    case PixelFormat::Gray8:   return "gray8";
    case PixelFormat::Bgr8:    return "bgr8";
    case PixelFormat::Rgb8:    return "rgb8";
    case PixelFormat::Bgra8:   return "bgra8";
    case PixelFormat::Rgba8:   return "rgba8";
  }
  return "unknown";
}

// Non-owning view over an image plane.
class ImageView {
 public:
  ImageView() noexcept = default;

  ImageView(const std::uint8_t* data,
            int width,
            int height,
            int stride_bytes,
            PixelFormat format) noexcept
      : data_{data}, width_{width}, height_{height},
        stride_bytes_{stride_bytes}, format_{format} {}

  const std::uint8_t* data()         const noexcept { return data_; }
  int                 width()        const noexcept { return width_; }
  int                 height()       const noexcept { return height_; }
  int                 stride_bytes() const noexcept { return stride_bytes_; }
  PixelFormat         format()       const noexcept { return format_; }

  bool empty() const noexcept {
    return data_ == nullptr || width_ <= 0 || height_ <= 0;
  }

  const std::uint8_t* row(int y) const noexcept {
    return data_ + static_cast<std::ptrdiff_t>(y) * stride_bytes_;
  }

 private:
  const std::uint8_t* data_{nullptr};
  int                 width_{0};
  int                 height_{0};
  int                 stride_bytes_{0};
  PixelFormat         format_{PixelFormat::Unknown};
};

// Owning image buffer. Pixel data is stored in a single std::vector
// indexed by (y * stride_bytes + x * bpp + channel).
class ImageBuffer {
 public:
  ImageBuffer() = default;

  ImageBuffer(int width, int height, PixelFormat format)
      : width_{width}, height_{height},
        stride_bytes_{width * bytes_per_pixel(format)},
        format_{format},
        data_(static_cast<std::size_t>(stride_bytes_) *
              static_cast<std::size_t>(height_), 0u) {}

  ImageBuffer(int width, int height, int stride_bytes, PixelFormat format)
      : width_{width}, height_{height},
        stride_bytes_{stride_bytes},
        format_{format},
        data_(static_cast<std::size_t>(stride_bytes_) *
              static_cast<std::size_t>(height_), 0u) {}

  int         width()        const noexcept { return width_; }
  int         height()       const noexcept { return height_; }
  int         stride_bytes() const noexcept { return stride_bytes_; }
  PixelFormat format()       const noexcept { return format_; }
  bool        empty()        const noexcept { return data_.empty(); }
  std::size_t size_bytes()   const noexcept { return data_.size(); }

  std::uint8_t*       data()       noexcept { return data_.data(); }
  const std::uint8_t* data() const noexcept { return data_.data(); }

  ImageView view() const noexcept {
    return ImageView{data_.data(), width_, height_, stride_bytes_, format_};
  }

 private:
  int                       width_{0};
  int                       height_{0};
  int                       stride_bytes_{0};
  PixelFormat               format_{PixelFormat::Unknown};
  std::vector<std::uint8_t> data_;
};

}  // namespace mscal

// camera_image_loader.cpp — GUI camera image resolve + OpenCV decode (M5o).

#include "workbench/camera_image_loader.hpp"

#include "workbench/camera_image_texture.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstring>

#include <sstream>

namespace mscal::gui::workbench {
namespace {

void record_attempt(std::vector<std::string>* attempts,
                    const std::filesystem::path& p) {
  if (attempts != nullptr) {
    attempts->push_back(p.string());
  }
}

bool path_is_regular_file(const std::filesystem::path& p) {
  std::error_code ec;
  return std::filesystem::is_regular_file(p, ec) && !ec;
}

std::vector<std::uint8_t> mat_to_rgba(const cv::Mat& bgr) {
  cv::Mat rgba;
  cv::cvtColor(bgr, rgba, cv::COLOR_BGR2RGBA);
  std::vector<std::uint8_t> out(static_cast<std::size_t>(rgba.total()) * 4u);
  if (rgba.isContinuous()) {
    std::memcpy(out.data(), rgba.data, out.size());
  } else {
    std::size_t row_bytes = static_cast<std::size_t>(rgba.cols) * 4u;
    for (int r = 0; r < rgba.rows; ++r) {
      std::memcpy(out.data() + static_cast<std::size_t>(r) * row_bytes, rgba.ptr(r),
                  row_bytes);
    }
  }
  return out;
}

}  // namespace

ResolvedCameraImagePath resolve_camera_image_path(
    const std::filesystem::path& image_dir,
    const std::string&           frame_path) {
  ResolvedCameraImagePath out;

  if (frame_path.empty()) {
    out.error = "frame_path is empty";
    return out;
  }

  const std::filesystem::path frame_p(frame_path);

  if (frame_p.is_absolute()) {
    record_attempt(&out.attempted, frame_p);
    if (path_is_regular_file(frame_p)) {
      out.ok         = true;
      out.path       = frame_p;
      out.match_kind = "absolute";
      return out;
    }
  }

  if (!image_dir.empty()) {
    if (!frame_p.is_absolute()) {
      const auto rel = image_dir / frame_p;
      record_attempt(&out.attempted, rel);
      if (path_is_regular_file(rel)) {
        out.ok         = true;
        out.path       = rel;
        out.match_kind = "relative";
        return out;
      }
    }

    const auto base = image_dir / frame_p.filename();
    record_attempt(&out.attempted, base);
    if (path_is_regular_file(base)) {
      out.ok         = true;
      out.path       = base;
      out.match_kind = "basename";
      return out;
    }
  }

  std::ostringstream msg;
  msg << "image not found for frame_path \"" << frame_path << "\"";
  if (!out.attempted.empty()) {
    msg << " (tried: ";
    for (std::size_t i = 0; i < out.attempted.size(); ++i) {
      if (i > 0) {
        msg << ", ";
      }
      msg << out.attempted[i];
    }
    msg << ')';
  }
  out.error = msg.str();
  return out;
}

void release_camera_image_texture(LoadedCameraImage& image) {
  if (image.texture_valid && image.texture_id != 0) {
    destroy_texture(image.texture_id);
  }
  image.texture_id    = 0;
  image.texture_valid = false;
}

LoadedCameraImage load_camera_image_to_texture(
    const std::filesystem::path& image_dir,
    const std::string&           frame_path) {
  LoadedCameraImage out;

  const auto resolved = resolve_camera_image_path(image_dir, frame_path);
  if (!resolved.ok) {
    out.error = resolved.error;
    return out;
  }

  out.path = resolved.path;

  const cv::Mat bgr = cv::imread(out.path.string(), cv::IMREAD_COLOR);
  if (bgr.empty()) {
    out.error = "OpenCV failed to decode image: " + out.path.string();
    return out;
  }

  out.width    = bgr.cols;
  out.height   = bgr.rows;
  out.channels = bgr.channels();

  const auto rgba = mat_to_rgba(bgr);
  const auto tex  = upload_rgba_texture(out.width, out.height, rgba);
  if (!tex.valid) {
    out.error = tex.error.empty() ? "texture upload failed" : tex.error;
    return out;
  }

  out.texture_id    = tex.texture_id;
  out.texture_valid = true;
  return out;
}

}  // namespace mscal::gui::workbench

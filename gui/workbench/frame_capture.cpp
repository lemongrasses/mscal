// frame_capture.cpp — PNG capture of a rendered GUI frame (M6j7).

#include "workbench/frame_capture.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace mscal::gui::workbench {

bool save_rgb_frame_png(const std::string& path, int width, int height,
                        const unsigned char* rgb_bottom_up) {
  if (path.empty() || width <= 0 || height <= 0 || rgb_bottom_up == nullptr) {
    return false;
  }
  // Wrap the caller's buffer, flip vertically (GL rows are bottom-up), and
  // convert RGB -> BGR for OpenCV's PNG writer.
  const cv::Mat rgb(height, width, CV_8UC3,
                    const_cast<unsigned char*>(rgb_bottom_up));
  cv::Mat flipped;
  cv::flip(rgb, flipped, 0);
  cv::Mat bgr;
  cv::cvtColor(flipped, bgr, cv::COLOR_RGB2BGR);
  try {
    return cv::imwrite(path, bgr);
  } catch (...) {
    return false;
  }
}

}  // namespace mscal::gui::workbench

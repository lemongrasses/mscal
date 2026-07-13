#include "mscal/backend/opencv_detectors/image_sharpness.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::backend::opencv_detectors {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;

Expected<double> compute_image_sharpness(
    const std::filesystem::path& image_path) {
  std::error_code ec;
  if (!std::filesystem::is_regular_file(image_path, ec)) {
    return Status::fail(ErrorCode::IoError,
                        "image not found: " + image_path.string());
  }
  const cv::Mat gray = cv::imread(image_path.string(), cv::IMREAD_GRAYSCALE);
  if (gray.empty()) {
    return Status::fail(ErrorCode::IoError,
                        "cannot decode image: " + image_path.string());
  }
  cv::Mat laplacian;
  cv::Laplacian(gray, laplacian, CV_64F);
  cv::Scalar mean, stddev;
  cv::meanStdDev(laplacian, mean, stddev);
  return stddev[0] * stddev[0];
}

}  // namespace mscal::backend::opencv_detectors

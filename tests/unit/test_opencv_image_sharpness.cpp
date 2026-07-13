// Unit tests for M7b variance-of-Laplacian image sharpness helper.

#include "check_macros.hpp"

#include <filesystem>
#include <fstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/backend/opencv_detectors/image_sharpness.hpp"

using mscal::backend::opencv_detectors::compute_image_sharpness;

int main() {
  const auto dir =
      std::filesystem::temp_directory_path() / "mscal_unit_image_sharpness";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);

  // Synthetic high-contrast checkerboard: strong Laplacian response.
  cv::Mat sharp(240, 320, CV_8UC1);
  for (int y = 0; y < sharp.rows; ++y) {
    for (int x = 0; x < sharp.cols; ++x) {
      sharp.at<unsigned char>(y, x) =
          (((x / 20) + (y / 20)) % 2 == 0) ? 255 : 0;
    }
  }
  cv::Mat blurred;
  cv::GaussianBlur(sharp, blurred, cv::Size(15, 15), 5.0);

  const auto sharp_path   = dir / "sharp.png";
  const auto blurred_path = dir / "blurred.png";
  MSCAL_CHECK(cv::imwrite(sharp_path.string(), sharp));
  MSCAL_CHECK(cv::imwrite(blurred_path.string(), blurred));

  const auto s1 = compute_image_sharpness(sharp_path);
  const auto s2 = compute_image_sharpness(blurred_path);
  MSCAL_CHECK(s1.ok());
  MSCAL_CHECK(s2.ok());
  MSCAL_CHECK(s1.value() > 0.0);
  MSCAL_CHECK(s2.value() > 0.0);
  // The blurred image must score clearly lower than the sharp original.
  MSCAL_CHECK(s2.value() < s1.value() * 0.5);

  // Deterministic: same file, same score.
  const auto s1_again = compute_image_sharpness(sharp_path);
  MSCAL_CHECK(s1_again.ok());
  MSCAL_CHECK_NEAR(s1_again.value(), s1.value(), 0.0);

  // Missing file and undecodable file both fail cleanly.
  const auto missing = compute_image_sharpness(dir / "missing.png");
  MSCAL_CHECK(!missing.ok());
  const auto bogus_path = dir / "bogus.png";
  {
    std::ofstream out(bogus_path);
    out << "not an image";
  }
  const auto bogus = compute_image_sharpness(bogus_path);
  MSCAL_CHECK(!bogus.ok());

  std::filesystem::remove_all(dir, ec);
  MSCAL_TEST_REPORT("unit_opencv_image_sharpness");
}

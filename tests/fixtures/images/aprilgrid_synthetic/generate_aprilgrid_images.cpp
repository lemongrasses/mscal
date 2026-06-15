// generate_aprilgrid_images.cpp — deterministic synthetic AprilGrid image
// generator for M5at detector tests.
//
// Renders a tag36h11 AprilGrid to a grayscale PNG using the AprilRobotics
// apriltag renderer (apriltag_to_image) composited onto a white canvas. Tags
// are laid out row-major with id = row * cols + col, matching the M5as
// AprilGrid convention (+x across columns, +y down rows). The physical gap is
// gap = tag_spacing * tag_size, here approximated in pixels.
//
// This tool is NOT part of the main build. It is committed alongside the
// generated PNG so the fixture is reproducible. Build it standalone against
// the project's vcpkg-installed apriltag + OpenCV:
//
//   cmake -S tests/fixtures/images/aprilgrid_synthetic -B /tmp/genbuild \
//     -DCMAKE_PREFIX_PATH=build/headless-ci/vcpkg_installed/x64-linux \
//     -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++-9
//   cmake --build /tmp/genbuild
//   /tmp/genbuild/gen_aprilgrid \
//     tests/fixtures/images/aprilgrid_synthetic/aprilgrid_3x3.png 3 3

#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}

int main(int argc, char** argv) {
  const std::string out_path =
      argc > 1 ? argv[1] : "aprilgrid_3x3.png";
  const int rows = argc > 2 ? std::atoi(argv[2]) : 3;
  const int cols = argc > 3 ? std::atoi(argv[3]) : 3;

  const int tag_px = 120;  // upscaled tag side in pixels
  const int gap_px = 36;   // 0.3 * tag_px (tag_spacing = 0.3)
  const int margin = 60;   // white quiet-zone border

  apriltag_family_t* fam = tag36h11_create();
  if (fam == nullptr) {
    std::cerr << "failed to create tag36h11 family\n";
    return 1;
  }

  const int W = margin * 2 + cols * tag_px + (cols - 1) * gap_px;
  const int H = margin * 2 + rows * tag_px + (rows - 1) * gap_px;
  cv::Mat canvas(H, W, CV_8UC1, cv::Scalar(255));

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int id = r * cols + c;
      image_u8_t* im = apriltag_to_image(fam, static_cast<uint32_t>(id));
      if (im == nullptr) {
        std::cerr << "failed to render tag id " << id << "\n";
        tag36h11_destroy(fam);
        return 1;
      }
      cv::Mat tag(im->height, im->width, CV_8UC1);
      for (int y = 0; y < im->height; ++y) {
        std::memcpy(tag.ptr(y), im->buf + y * im->stride,
                    static_cast<size_t>(im->width));
      }
      image_u8_destroy(im);

      cv::Mat big;
      cv::resize(tag, big, cv::Size(tag_px, tag_px), 0, 0, cv::INTER_NEAREST);
      const int x0 = margin + c * (tag_px + gap_px);
      const int y0 = margin + r * (tag_px + gap_px);
      big.copyTo(canvas(cv::Rect(x0, y0, tag_px, tag_px)));
    }
  }

  tag36h11_destroy(fam);

  if (!cv::imwrite(out_path, canvas)) {
    std::cerr << "failed to write " << out_path << "\n";
    return 1;
  }
  std::cout << "wrote " << out_path << " (" << W << "x" << H << ", " << rows
            << "x" << cols << " grid)\n";
  return 0;
}

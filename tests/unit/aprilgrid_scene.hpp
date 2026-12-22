#pragma once

// A 3 x 3 AprilGrid (tag36h11, two border bits, as Kalibr prints it) and a checkerboard beside it on the same plane, drawn by
// the same code, with every corner known. Nothing goes through a texture: each sub-pixel asks the board whether it is black
// there. Pixel centres at integers: sub-pixel i of S lies at (i + 0.5) / S - 0.5. The checkerboard is the control of that.

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}

namespace mscal::testing {

struct AprilGridScene {
  static constexpr int kTags = 3, kRows = 5, kCols = 6;  // tags each way; inner corners of the checkerboard
  static constexpr double kSpacing = 0.3, kPitch = 1 + kSpacing, kSquare = 0.5;  // in tag sides
  static constexpr double kBoardX = kTags * kPitch + 0.8, kBoardY = 0.3;         // the checkerboard's outer corner
  static constexpr double kWidth = kBoardX + (kCols + 1) * kSquare, kHeight = kTags * kPitch;

  double gap = kSpacing;     // from a tag's corner to the small black square beside it, in tag sides; kSpacing: no squares
  bool checkerboard = true;

  AprilGridScene() {
    apriltag_family_t* f = tag36h11_create();
    for (int id = 0; id < kTags * kTags; ++id) {
      for (std::uint32_t i = 0; i < f->nbits; ++i) {  // data one cell further in than with one border bit
        white_[id][f->bit_y[i] + 1][f->bit_x[i] + 1] = ((f->codes[id] >> (f->nbits - 1 - i)) & 1) != 0;
      }
    }
    tag36h11_destroy(f);
  }

  // (u, v) in tag sides: right and down from the first tag's corner.
  bool black(double u, double v) const {
    const double half = kSpacing / 2 - gap;
    if (half > 1e-9) {
      const auto nearest = [](double x) { return std::round((x + kSpacing / 2) / kPitch) * kPitch - kSpacing / 2; };
      const double a = nearest(u), b = nearest(v), end = kTags * kPitch;
      if (a > -kPitch / 2 && b > -kPitch / 2 && a < end && b < end && std::abs(u - a) < half && std::abs(v - b) < half) return true;
    }
    if (u >= 0 && v >= 0) {
      const int c = static_cast<int>(u / kPitch), r = static_cast<int>(v / kPitch);
      const double a = u - c * kPitch, b = v - r * kPitch;
      if (c < kTags && r < kTags && a < 1 && b < 1) return !white_[r * kTags + c][std::min(9, static_cast<int>(b * 10))][std::min(9, static_cast<int>(a * 10))];
    }
    const double x = (u - kBoardX) / kSquare, y = (v - kBoardY) / kSquare;
    return checkerboard && x >= 0 && y >= 0 && x < kCols + 1 && y < kRows + 1 && (static_cast<int>(x) + static_cast<int>(y)) % 2 == 0;
  }

  // H: from (u, v, 1) to pixels.
  cv::Mat render(const cv::Matx33d& H, cv::Size size, double blur, double noise, std::uint64_t seed) const {
    constexpr int S = 5;
    const cv::Matx33d back = H.inv();
    cv::Mat img(size, CV_32F);
    for (int y = 0; y < size.height; ++y) {
      for (int x = 0; x < size.width; ++x) {
        int dark = 0;
        for (int a = 0; a < S; ++a) {
          for (int b = 0; b < S; ++b) {
            const cv::Vec3d p = back * cv::Vec3d(x + (b + 0.5) / S - 0.5, y + (a + 0.5) / S - 0.5, 1);
            dark += black(p[0] / p[2], p[1] / p[2]) ? 1 : 0;
          }
        }
        img.at<float>(y, x) = 210.F - 170.F * static_cast<float>(dark) / (S * S);
      }
    }
    if (blur > 0) cv::GaussianBlur(img, img, {}, blur);
    cv::Mat n(size, CV_32F), out;
    cv::RNG rng(seed);
    rng.fill(n, cv::RNG::NORMAL, 0, noise);
    img += n;
    img.convertTo(out, CV_8U);
    return out;
  }

  static cv::Point2d at(const cv::Matx33d& H, double u, double v) {
    const cv::Vec3d p = H * cv::Vec3d(u, v, 1);
    return {p[0] / p[2], p[1] / p[2]};
  }

 private:
  bool white_[kTags * kTags][10][10] = {};
};

}  // namespace mscal::testing

#pragma once

// An AprilGrid (tag36h11, two border bits, as Kalibr prints it; 3 x 3 tags unless said otherwise) and a checkerboard beside it on the same plane, drawn by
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

template <int Tags>
struct AprilGridSceneOf {
  static constexpr int kTags = Tags, kRows = 5, kCols = 6;  // tags each way; inner corners of the checkerboard
  static constexpr double kSpacing = 0.3, kPitch = 1 + kSpacing, kSquare = 0.5;  // in tag sides
  static constexpr double kBoardX = kTags * kPitch + 0.8, kBoardY = 0.3;         // the checkerboard's outer corner
  static constexpr double kWidth = kBoardX + (kCols + 1) * kSquare, kHeight = kTags * kPitch;

  double gap = kSpacing;     // from a tag's corner to the small black square beside it, in tag sides; kSpacing: no squares
  bool checkerboard = true;
  double spacing = kSpacing;  // between two tags, in tag sides
  bool first_row_below = false;  // tag 0 at the bottom left, as Kalibr prints it: needed for a pose; false: at the top left

  // The part of the tags' extent that a cover leaves free, along x (0) or y (1), as shares of it. A tag shows whole or not at all: cut inside its
  // black border it would still be read, with its corners at the edge of the cover.
  int cover_axis = 0;
  double free_from = 0, free_to = 1;

  AprilGridSceneOf() {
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
    const double pitch = 1 + spacing, half = spacing / 2 - gap;
    if (half > 1e-9) {
      const auto nearest = [&](double x) { return std::round((x + spacing / 2) / pitch) * pitch - spacing / 2; };
      const double a = nearest(u), b = nearest(v), end = kTags * pitch;
      if (a > -pitch / 2 && b > -pitch / 2 && a < end && b < end && std::abs(u - a) < half && std::abs(v - b) < half) return true;
    }
    if (u >= 0 && v >= 0) {
      const int c = static_cast<int>(u / pitch), r = static_cast<int>(v / pitch);
      const double a = u - c * pitch, b = v - r * pitch;
      if (c < kTags && r < kTags && a < 1 && b < 1) {
        const double extent = kTags * pitch - spacing, first = (cover_axis == 0 ? c : r) * pitch;
        if (first < free_from * extent - 1e-9 || first + 1 > free_to * extent + 1e-9) return false;
        return !white_[(first_row_below ? kTags - 1 - r : r) * kTags + c][std::min(9, static_cast<int>(b * 10))][std::min(9, static_cast<int>(a * 10))];
      }
    }
    const double x = (u - kBoardX) / kSquare, y = (v - kBoardY) / kSquare;
    return checkerboard && x >= 0 && y >= 0 && x < kCols + 1 && y < kRows + 1 && (static_cast<int>(x) + static_cast<int>(y)) % 2 == 0;
  }

  // H: from (u, v, 1) to pixels.
  cv::Mat render(const cv::Matx33d& H, cv::Size size, double blur, double noise, std::uint64_t seed) const {
    const cv::Matx33d back = H.inv();
    return render_by(
        [&](double x, double y) {
          const cv::Vec3d p = back * cv::Vec3d(x, y, 1);
          return black(p[0] / p[2], p[1] / p[2]);
        },
        size, blur, noise, seed);
  }

  // The same through any camera: is_black(x, y) says what the pixel position (x, y) sees.
  template <typename IsBlack>
  static cv::Mat render_by(const IsBlack& is_black, cv::Size size, double blur, double noise, std::uint64_t seed) {
    constexpr int S = 5;
    cv::Mat img(size, CV_32F);
    for (int y = 0; y < size.height; ++y) {
      for (int x = 0; x < size.width; ++x) {
        int dark = 0;
        for (int a = 0; a < S; ++a) {
          for (int b = 0; b < S; ++b) {
            dark += is_black(x + (b + 0.5) / S - 0.5, y + (a + 0.5) / S - 0.5) ? 1 : 0;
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

using AprilGridScene = AprilGridSceneOf<3>;

// A board of 6 x 6 tags as a camera sees it: its middle at (x, y) of a 960 x 600 picture, slanted and a little turned.
inline const char* const kSeenGrid = R"({"type": "aprilgrid", "tag_rows": 6, "tag_cols": 6, "tag_size_m": 0.066, "tag_spacing": 0.3, "tag_border_bits": 2, "separate_corners": 0})";
inline cv::Mat seen_grid(double x, double y, double tag = 42, double slant = 0.1, double degrees = 4) {
  static const auto scene = [] {
    AprilGridSceneOf<6> s;
    s.checkerboard = false, s.first_row_below = true;
    return s;
  }();
  const double middle = 3 * scene.kPitch - scene.kSpacing / 2, c = std::cos(degrees * CV_PI / 180), sn = std::sin(degrees * CV_PI / 180);
  const cv::Matx33d to_middle(1, 0, -middle, 0, 1, -middle, 0, 0, 1), seen(tag * c, -tag * sn, 0, tag * sn, tag * c, 0, slant * 0.12, slant * 0.05, 1), there(1, 0, x, 0, 1, y, 0, 0, 1);
  return scene.render(there * seen * to_middle, {960, 600}, 0.8, 2.0, 7);
}

}  // namespace mscal::testing

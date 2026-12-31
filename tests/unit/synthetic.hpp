#pragma once

// Synthetic scenes with known ground truth for tests.

#include <filesystem>
#include <fstream>
#include <random>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "draws.hpp"

namespace mscal::testing {

struct Pose {
  cv::Vec3d rvec, tvec;
};

// Poses looking at a planar target of size (w, h) metres from 0.5-0.9 m, tilted up to ~35 deg.
inline std::vector<Pose> random_poses(int n, double w, double h, unsigned seed = 7) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> tilt(-0.6, 0.6), dist(0.5, 0.9), shift(-0.15, 0.15);
  std::vector<Pose> out;
  for (int i = 0; i < n; ++i) {
    cv::Vec3d r = draw_vec3(tilt, rng);
    r[2] *= 0.5;
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    // Place the target centre in front of the camera.
    const cv::Vec3d centre(w / 2, h / 2, 0);
    const double z = dist(rng);  // z first: draws.hpp
    const double y = shift(rng);
    const double x = shift(rng);
    const cv::Vec3d t = cv::Vec3d(x, y, z) - R * centre;
    out.push_back({r, t});
  }
  return out;
}

// Moves every `every`-th pose sideways (camera x/y) so that the target, including `border_m` around its
// (w, h) corner extent, ends `margin_px` from the image border, cycling through the 8 edge and corner
// directions: a calibration recording whose corners reach the outer band of the image (intrinsics
// validator 1.2 radial_coverage). Distortion-free projection with K.
inline void push_to_edges(std::vector<Pose>& poses, double w, double h, const cv::Matx33d& K, cv::Size size, int every = 2,
                          double border_m = 0.045, double margin_px = 4.0) {
  static const int dirs[8][2] = {{1, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 0}, {0, 1}, {-1, 0}, {0, -1}};
  const std::vector<cv::Point3d> outline = {{-border_m, -border_m, 0}, {w + border_m, -border_m, 0},
                                            {-border_m, h + border_m, 0}, {w + border_m, h + border_m, 0}};
  int k = 0;
  for (std::size_t i = 0; i < poses.size(); i += static_cast<std::size_t>(every), ++k) {
    Pose& p = poses[i];
    const int* d = dirs[k % 8];
    for (int it = 0; it < 4; ++it) {
      cv::Matx33d R;
      cv::Rodrigues(p.rvec, R);
      double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9, z = 0;
      for (const auto& o : outline) {
        const cv::Vec3d c = R * cv::Vec3d(o.x, o.y, o.z) + p.tvec;
        const double u = K(0, 0) * c[0] / c[2] + K(0, 2), v = K(1, 1) * c[1] / c[2] + K(1, 2);
        min_x = std::min(min_x, u), max_x = std::max(max_x, u), min_y = std::min(min_y, v), max_y = std::max(max_y, v);
        z += c[2] / 4;
      }
      const double dx = d[0] > 0 ? size.width - margin_px - max_x : d[0] < 0 ? margin_px - min_x : 0.0;
      const double dy = d[1] > 0 ? size.height - margin_px - max_y : d[1] < 0 ? margin_px - min_y : 0.0;
      p.tvec[0] += dx * z / K(0, 0);
      p.tvec[1] += dy * z / K(1, 1);
    }
  }
}

// A picture file whose header says 40000 x 40000: OpenCV throws when it is read (it returns an empty picture for most damage).
inline std::filesystem::path write_damaged_png(const std::filesystem::path& file) {
  static constexpr unsigned char kBytes[] = {
      0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a, 0, 0, 0, 0x0d, 'I', 'H', 'D', 'R', 0, 0, 0x9c, 0x40, 0, 0, 0x9c, 0x40,
      8, 0, 0, 0, 0, 0x74, 0x67, 0x51, 0xd9, 0, 0, 0, 9, 'I', 'D', 'A', 'T', 0x78, 0x9c, 0x63, 0, 0, 0, 1, 0, 1, 0x5e, 0xff, 0x7d, 0xf9,
      0, 0, 0, 0, 'I', 'E', 'N', 'D', 0xae, 0x42, 0x60, 0x82};
  std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(kBytes), sizeof(kBytes));
  return file;
}

// Renders a pinhole (distortion-free) image of a checkerboard with `rows` x `cols` inner corners. `square`: from one row to the next, and from one
// column to the next too unless `column` says another size.
inline cv::Mat render_checkerboard(const cv::Matx33d& K, const Pose& pose, int rows, int cols, double square,
                                   cv::Size size, double column = 0) {
  constexpr int px = 40;      // texture pixels per square
  constexpr int margin = 1;   // white border, in squares
  const int tw = (cols + 1 + 2 * margin) * px, th = (rows + 1 + 2 * margin) * px;
  cv::Mat tex(th, tw, CV_8U, cv::Scalar(255));
  for (int r = 0; r < rows + 1; ++r) {
    for (int c = 0; c < cols + 1; ++c) {
      if ((r + c) % 2 == 0) {
        cv::rectangle(tex, cv::Rect((c + margin) * px, (r + margin) * px, px, px), cv::Scalar(0), cv::FILLED);
      }
    }
  }
  // texture pixel -> board metres. OpenCV pixel centres are integer coordinates, so the
  // edge between texture pixels k*px-1 and k*px lies at k*px - 0.5; inner corner (0,0) is
  // at texture coordinate (1+margin)*px - 0.5.
  const double s = square / px;
  const double off = s * 0.5 - (1 + margin) * square;
  const double k = column > 0 ? column / square : 1;
  const cv::Matx33d A(s * k, 0, off * k, 0, s, off, 0, 0, 1);
  cv::Matx33d R;
  cv::Rodrigues(pose.rvec, R);
  const cv::Matx33d P(R(0, 0), R(0, 1), pose.tvec[0], R(1, 0), R(1, 1), pose.tvec[1], R(2, 0), R(2, 1), pose.tvec[2]);
  const cv::Matx33d H = K * P * A;
  cv::Mat img;
  cv::warpPerspective(tex, img, cv::Mat(H), size, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(128));
  return img;
}

// A board of a multi-board scene: inner corners, rotation, and the board centre in the camera frame.
struct PlacedBoard {
  int rows, cols;
  cv::Vec3d rvec, centre;
};

// Pose of a placed board (object frame origin at its first inner corner).
inline Pose placed_pose(const PlacedBoard& b, double square) {
  cv::Matx33d R;
  cv::Rodrigues(b.rvec, R);
  return {b.rvec, b.centre - R * cv::Vec3d((b.cols - 1) * square / 2, (b.rows - 1) * square / 2, 0)};
}

// Several boards in one pinhole image, rendered 4x supersampled and area-averaged (plain warping
// aliases ~15 px squares by ~0.3 px). Background is 128.
inline cv::Mat render_board_set(const cv::Matx33d& K, const std::vector<PlacedBoard>& boards, double square, cv::Size size) {
  constexpr int ss = 4;  // pixel centres: x_hi = 4 x + 1.5
  const cv::Matx33d K_hi(ss * K(0, 0), 0, ss * K(0, 2) + 1.5, 0, ss * K(1, 1), ss * K(1, 2) + 1.5, 0, 0, 1);
  cv::Mat hi(size.height * ss, size.width * ss, CV_8U, cv::Scalar(128));
  for (const auto& b : boards) {
    const cv::Mat board = render_checkerboard(K_hi, placed_pose(b, square), b.rows, b.cols, square, hi.size());
    board.copyTo(hi, board != 128);
  }
  cv::Mat img;
  cv::resize(hi, img, size, 0, 0, cv::INTER_AREA);
  return img;
}

}  // namespace mscal::testing

#pragma once

// Synthetic scenes with known ground truth for tests.

#include <random>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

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
    cv::Vec3d r(tilt(rng), tilt(rng), tilt(rng) * 0.5);
    cv::Matx33d R;
    cv::Rodrigues(r, R);
    // Place the target centre in front of the camera.
    const cv::Vec3d centre(w / 2, h / 2, 0);
    const cv::Vec3d t = cv::Vec3d(shift(rng), shift(rng), dist(rng)) - R * centre;
    out.push_back({r, t});
  }
  return out;
}

// Renders a pinhole (distortion-free) image of a checkerboard with `rows` x `cols` inner corners.
inline cv::Mat render_checkerboard(const cv::Matx33d& K, const Pose& pose, int rows, int cols, double square,
                                   cv::Size size) {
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
  const cv::Matx33d A(s, 0, off, 0, s, off, 0, 0, 1);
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

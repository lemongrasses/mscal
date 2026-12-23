#pragma once

// Synthetic static LiDAR-camera calibration scene (known answer), written in kitti_raw layout:
// 12 checkerboards (3 on a wall, 7 free-standing, 2 small distant ones), a floor, and LiDAR points
// sampled on all surfaces, mapped into the LiDAR frame by a known T_cam_lidar.

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "draws.hpp"
#include "synthetic.hpp"

namespace mscal::testing {

struct LidarCameraScene {
  cv::Matx33d K{600, 0, 640, 0, 600, 360, 0, 0, 1};
  cv::Size size{1280, 720};
  double square = 0.10;
  std::vector<PlacedBoard> boards;
  cv::Matx33d R;  // x_cam = R x_lidar + t
  cv::Vec3d t{0.06, -0.08, -0.27};

  LidarCameraScene() {
    cv::Rodrigues(cv::Vec3d(0.02, -0.03, 0.01), R);
    R = R * cv::Matx33d(0, -1, 0, 0, 0, -1, 1, 0, 0);  // camera RDF <- LiDAR FLU, rotated ~2 deg
    const auto at = [&](double u, double v, double z) { return cv::Vec3d((u - 640) * z / 600, (v - 360) * z / 600, z); };
    // On the wall (z = 6): frontal.
    boards.push_back({4, 5, {0, 0, 0}, at(430, 270, 6.0)});
    boards.push_back({4, 5, {0, 0, 0}, at(640, 250, 6.0)});
    boards.push_back({4, 5, {0, 0, 0}, at(850, 270, 6.0)});
    // Small and distant, free-standing.
    boards.push_back({3, 4, {0, 0.35, 0}, at(200, 230, 5.2)});
    boards.push_back({3, 4, {0.2, -0.3, 0}, at(1080, 230, 5.2)});
    // Free-standing near boards with different tilts.
    boards.push_back({4, 5, {0, 0.6, 0}, at(200, 430, 3.0)});
    boards.push_back({4, 5, {0.5, 0, 0}, at(420, 430, 3.0)});
    boards.push_back({4, 5, {0.1, -0.5, 0}, at(640, 430, 3.0)});
    boards.push_back({4, 5, {-0.4, 0.3, 0}, at(860, 430, 3.0)});
    boards.push_back({4, 5, {0.2, -0.65, 0.1}, at(1080, 430, 3.0)});
    boards.push_back({4, 5, {0.8, 0.2, 0}, at(420, 600, 3.2)});
    boards.push_back({4, 5, {0.7, -0.3, 0}, at(860, 600, 3.2)});
  }

  cv::Mat image() const { return render_board_set(K, boards, square, size); }

  // Points in the camera frame on the wall (z = 6), the floor (y = 1.6) and every free-standing
  // board (wall-mounted boards are part of the wall), with isotropic noise.
  std::vector<cv::Vec3d> camera_points(double noise, unsigned seed) const {
    std::mt19937 rng(seed);
    std::normal_distribution<double> e(0.0, noise);
    std::vector<cv::Vec3d> pts;
    const auto jitter = [&](cv::Vec3d p) { return p + draw_vec3(e, rng); };
    for (double x = -5; x <= 5; x += 0.03) {
      for (double y = -2.5; y <= 1.6; y += 0.03) pts.push_back(jitter({x, y, 6.0}));
    }
    for (double x = -5; x <= 5; x += 0.05) {
      for (double z = 1.0; z <= 6.0; z += 0.05) pts.push_back(jitter({x, 1.6, z}));
    }
    for (std::size_t i = 3; i < boards.size(); ++i) {
      const auto& b = boards[i];
      const Pose pose = placed_pose(b, square);
      cv::Matx33d Rb;
      cv::Rodrigues(pose.rvec, Rb);
      for (double x = -2 * square; x <= (b.cols + 1) * square; x += 0.015) {
        for (double y = -2 * square; y <= (b.rows + 1) * square; y += 0.015) pts.push_back(jitter(Rb * cv::Vec3d(x, y, 0) + pose.tvec));
      }
    }
    return pts;
  }

  // A rotating multi-beam scan like KITTI's HDL-64E (64 beams, +2 to -24.8 deg elevation, 0.17 deg
  // azimuth, +-60 deg) ray-cast from the LiDAR origin onto the wall, floor and free-standing boards,
  // with range noise along each ray. Points are in the camera frame. Boards get few, ring-ordered
  // points (vertically ~2 cm apart at 3 m), unlike the dense grid of camera_points.
  std::vector<cv::Vec3d> ring_points(double noise, unsigned seed) const {
    std::mt19937 rng(seed);
    std::normal_distribution<double> e(0.0, noise);
    const cv::Vec3d o = t;  // LiDAR origin in the camera frame
    struct Rect {
      cv::Matx33d R;
      cv::Vec3d p;
      double x0, x1, y0, y1;
    };
    std::vector<Rect> rects;
    for (std::size_t i = 3; i < boards.size(); ++i) {
      const auto& b = boards[i];
      const Pose pose = placed_pose(b, square);
      Rect r;
      cv::Rodrigues(pose.rvec, r.R);
      r.p = pose.tvec;
      r.x0 = -2 * square, r.x1 = (b.cols + 1) * square, r.y0 = -2 * square, r.y1 = (b.rows + 1) * square;
      rects.push_back(r);
    }
    std::vector<cv::Vec3d> pts;
    constexpr double kDeg = CV_PI / 180.0;
    for (int beam = 0; beam < 64; ++beam) {
      const double el = (2.0 - beam * 26.8 / 63.0) * kDeg;
      for (double az = -60.0; az <= 60.0; az += 0.17) {
        const cv::Vec3d d = R * cv::Vec3d(std::cos(el) * std::cos(az * kDeg), std::cos(el) * std::sin(az * kDeg), std::sin(el));
        double best = 1e9;
        if (d[2] > 1e-9) {  // wall z = 6
          const double l = (6.0 - o[2]) / d[2];
          const cv::Vec3d h = o + l * d;
          if (std::abs(h[0]) <= 5 && h[1] >= -2.5 && h[1] <= 1.6) best = std::min(best, l);
        }
        if (d[1] > 1e-9) {  // floor y = 1.6
          const double l = (1.6 - o[1]) / d[1];
          const cv::Vec3d h = o + l * d;
          if (std::abs(h[0]) <= 5 && h[2] >= 1.0 && h[2] <= 6.0) best = std::min(best, l);
        }
        for (const auto& r : rects) {
          const cv::Vec3d n(r.R(0, 2), r.R(1, 2), r.R(2, 2));
          const double den = n.dot(d);
          if (std::abs(den) < 1e-9) continue;
          const double l = n.dot(r.p - o) / den;
          if (l <= 0 || l >= best) continue;
          const cv::Vec3d q = r.R.t() * (o + l * d - r.p);
          if (q[0] >= r.x0 && q[0] <= r.x1 && q[1] >= r.y0 && q[1] <= r.y1) best = l;
        }
        if (best < 1e8 && best < 30) pts.push_back(o + (best + e(rng)) * d);
      }
    }
    return pts;
  }

  // Writes image_00/ (two identical frames) and velodyne_points/ (two .bin scans). `range_scale`
  // scales every LiDAR range (a range-calibration error), 1 = exact. `rings`: ring_points instead
  // of the dense grid.
  void write_kitti_raw(const std::filesystem::path& dir, double noise, unsigned seed, double range_scale = 1.0,
                       bool rings = false) const {
    namespace fs = std::filesystem;
    fs::create_directories(dir / "image_00" / "data");
    fs::create_directories(dir / "velodyne_points" / "data");
    const cv::Mat img = image();
    std::ofstream its(dir / "image_00" / "timestamps.txt"), vts(dir / "velodyne_points" / "timestamps.txt");
    const auto pts = rings ? ring_points(noise, seed) : camera_points(noise, seed);
    for (int f = 0; f < 2; ++f) {
      char name[32];
      std::snprintf(name, sizeof(name), "%010d", f);
      cv::imwrite((dir / "image_00" / "data" / (std::string(name) + ".png")).string(), img);
      its << "2011-09-26 15:52:4" << f << ".000000000\n";
      vts << "2011-09-26 15:52:4" << f << ".010000000\n";
      std::ofstream bin(dir / "velodyne_points" / "data" / (std::string(name) + ".bin"), std::ios::binary);
      for (std::size_t i = static_cast<std::size_t>(f); i < pts.size(); i += 2) {  // alternate points per scan
        const cv::Vec3d l = range_scale * (R.t() * (pts[i] - t));
        const float v[4] = {static_cast<float>(l[0]), static_cast<float>(l[1]), static_cast<float>(l[2]), 0.f};
        bin.write(reinterpret_cast<const char*>(v), sizeof(v));
      }
    }
  }
};

}  // namespace mscal::testing

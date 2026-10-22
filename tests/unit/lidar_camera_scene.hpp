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
    const auto jitter = [&](cv::Vec3d p) { return p + cv::Vec3d(e(rng), e(rng), e(rng)); };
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

  // Writes image_00/ (two identical frames) and velodyne_points/ (two .bin scans). `range_scale`
  // scales every LiDAR range (a range-calibration error), 1 = exact.
  void write_kitti_raw(const std::filesystem::path& dir, double noise, unsigned seed, double range_scale = 1.0) const {
    namespace fs = std::filesystem;
    fs::create_directories(dir / "image_00" / "data");
    fs::create_directories(dir / "velodyne_points" / "data");
    const cv::Mat img = image();
    std::ofstream its(dir / "image_00" / "timestamps.txt"), vts(dir / "velodyne_points" / "timestamps.txt");
    const auto pts = camera_points(noise, seed);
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

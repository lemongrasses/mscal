#pragma once

// Synthetic LiDAR-IMU recording with a known answer, written in the ASL layout of
// scripts/convert/rosbag1_lidar_imu.py (mav0/imu0/data.csv, mav0/lidar0/data.csv + data/<ns>.xyzit).
// A room (walls, floor, ceiling) with boxes; the IMU moves on a smooth trajectory; a spinning
// multi-beam LiDAR fires each point at its own time (so the sweep is distorted by the motion) and
// stores it in the LiDAR frame at that time with its time after the scan timestamp.
//
// Truth: p_imu = R_il p_lidar + t_il; t_imu = t_lidar + shift_s (the LiDAR clock lags).

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "draws.hpp"

namespace mscal::testing {

struct LidarImuScene {
  cv::Matx33d R_il;
  cv::Vec3d t_il{0.05, -0.03, 0.12};
  double shift_s = 0.015;
  cv::Vec3d gyro_bias{0.002, -0.001, 0.003}, accel_bias{0.05, -0.03, 0.02};
  double duration_s = 16, imu_rate = 400, lidar_rate = 10;
  int beams = 16, columns = 512;
  double gyro_noise = 1e-3, accel_noise = 1e-2, range_noise = 0.01;
  bool single_axis = false;  // rotate about the IMU z axis only (rotation not observable)
  double imu_gap_s = 0, imu_gap_period_s = 2;  // the IMU loses this long at the start of every period
  double imu_gaps_from_s = 0;                  // from here on
  // The turning of step 2 (docs/guide/collect.md) instead: quick circling of 6.5 deg, once round in 1.2 s, for 10 s, then tilting sideways with
  // a push of 0.2 m for 7 s, and again, circling the other way round; at a varying speed and with some unrest, as by hand. The rig turns about
  // a point 0.5 m behind the IMU. This is the turning that KI-52 was found with.
  bool quick_circling = false;
  double rotation_speed = 1.0;  // scales the rotation's time axis (angular rates x this), not the translation

  LidarImuScene() {
    // An Ouster-like mount: about 180 deg about x, plus a few degrees.
    cv::Rodrigues(cv::Vec3d(CV_PI, 0, 0), R_il);
    cv::Matx33d d;
    cv::Rodrigues(cv::Vec3d(0.03, -0.05, 0.08), d);
    R_il = d * R_il;
  }

  // IMU pose in the world (room) frame: p_w = R_wi p_i + p_wi.
  void pose(double t, cv::Matx33d* R, cv::Vec3d* p) const {
    if (quick_circling) {
      const auto gate = [](double x) { return 1.0 / (1.0 + std::exp(-x / 0.15)); };
      const double u = std::fmod(t, 17.0), tilt = gate(u - 10.0) * gate(15.5 - u), circle = 1.0 - tilt;
      const double a = 6.5 * CV_PI / 180, b = 15 * CV_PI / 180, round = 2 * CV_PI / 1.2 * t + 0.5 * std::sin(1.9 * t) + 0.3 * std::sin(3.1 * t + 1.0);
      const double way = std::fmod(t + 4.0, 34.0) < 17.0 ? 1.0 : -1.0;  // it changes while the rig tilts
      cv::Matx33d around, across;
      cv::Rodrigues(cv::Vec3d(0, way * circle * a * std::sin(round), circle * a * std::cos(round)), around);
      cv::Rodrigues(cv::Vec3d(tilt * b * std::sin(2.33 * t + 0.6 * std::sin(1.3 * t)), 0, 0), across);
      const cv::Vec3d unrest(std::sin(4.1 * t), std::sin(5.3 * t + 1), std::sin(4.7 * t + 2));
      cv::Matx33d hand;
      cv::Rodrigues(0.02 * unrest, hand);
      *R = around * across * hand;
      *p = cv::Vec3d(tilt * 0.2 * std::sin(2 * CV_PI * 0.45 * t), 0, 1.5) + *R * cv::Vec3d(0.5, 0, 0);
      return;
    }
    *p = {0.6 * std::sin(0.7 * t), 0.5 * std::sin(0.9 * t + 1.0), 1.5 + 0.25 * std::sin(1.3 * t + 2.0)};
    t *= rotation_speed;
    const cv::Vec3d th = single_axis ? cv::Vec3d(0, 0, 0.9 * std::sin(0.9 * t + 1.0))
                                     : cv::Vec3d(0.5 * std::sin(1.5 * t), 0.45 * std::sin(1.3 * t + 0.5), 0.9 * std::sin(0.9 * t + 1.0));
    cv::Rodrigues(th, *R);
  }
  cv::Vec3d acceleration_w(double t) const {
    if (quick_circling) {
      constexpr double h = 1e-3;
      cv::Matx33d R;
      cv::Vec3d a, b, c;
      pose(t - h, &R, &a), pose(t, &R, &b), pose(t + h, &R, &c);
      return (a - 2 * b + c) * (1.0 / (h * h));
    }
    return {-0.6 * 0.49 * std::sin(0.7 * t), -0.5 * 0.81 * std::sin(0.9 * t + 1.0), -0.25 * 1.69 * std::sin(1.3 * t + 2.0)};
  }
  cv::Vec3d gyro_true(double t) const {  // body angular velocity, central difference of R_wi
    constexpr double h = 1e-3;  // cv::Rodrigues gives 0 for a turn below 1e-5 rad: with 1e-5 s that was every rate below 0.5 rad/s
    cv::Matx33d R0, R1;
    cv::Vec3d p;
    pose(t - h, &R0, &p);
    pose(t + h, &R1, &p);
    cv::Vec3d w;
    cv::Rodrigues(R0.t() * R1, w);
    return w * (1.0 / (2 * h));
  }

  // Distance along the ray to the room or a box (axis-aligned), or -1.
  static double cast(const cv::Vec3d& o, const cv::Vec3d& d) {
    double best = 1e9;
    const cv::Vec3d lo_room(-6, -4, 0), hi_room(6, 4, 4);
    for (int k = 0; k < 3; ++k) {  // inside the room: the exit face
      if (std::abs(d[k]) < 1e-12) continue;
      const double t = ((d[k] > 0 ? hi_room[k] : lo_room[k]) - o[k]) / d[k];
      if (t > 0) best = std::min(best, t);
    }
    static const std::array<std::array<cv::Vec3d, 2>, 4> boxes{{{cv::Vec3d(2, 1, 0), cv::Vec3d(3, 2.2, 1.5)},
                                                                 {cv::Vec3d(-3.5, -2.5, 0), cv::Vec3d(-2.2, -1.2, 2.2)},
                                                                 {cv::Vec3d(-0.5, 2.8, 0), cv::Vec3d(0.4, 3.5, 4)},
                                                                 {cv::Vec3d(3.5, -3, 0.8), cv::Vec3d(4.5, -2, 2.5)}}};
    for (const auto& b : boxes) {  // slab method
      double t0 = 0, t1 = 1e9;
      bool hit = true;
      for (int k = 0; k < 3 && hit; ++k) {
        if (std::abs(d[k]) < 1e-12) {
          if (o[k] < b[0][k] || o[k] > b[1][k]) hit = false;
          continue;
        }
        double a = (b[0][k] - o[k]) / d[k], c = (b[1][k] - o[k]) / d[k];
        if (a > c) std::swap(a, c);
        t0 = std::max(t0, a), t1 = std::min(t1, c);
        if (t0 > t1) hit = false;
      }
      if (hit && t0 > 0) best = std::min(best, t0);
    }
    return best < 1e8 ? best : -1;
  }

  void write(const std::filesystem::path& dir, unsigned seed) const {
    namespace fs = std::filesystem;
    std::mt19937 rng(seed);
    std::normal_distribution<double> n01(0.0, 1.0);
    const fs::path m = dir / "mav0";
    fs::create_directories(m / "imu0");
    fs::create_directories(m / "lidar0" / "data");
    constexpr std::int64_t kOrigin = 1600000000LL * 1000000000LL;
    const cv::Vec3d g_w(0, 0, -9.81);
    {
      std::ofstream imu(m / "imu0" / "data.csv");
      imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
             "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
      imu.precision(10);
      for (int i = 0; i <= static_cast<int>(duration_s * imu_rate); ++i) {
        const double t = i / imu_rate;
        cv::Matx33d R;
        cv::Vec3d p;
        pose(t, &R, &p);
        const cv::Vec3d w = gyro_true(t) + gyro_bias + gyro_noise * draw_vec3(n01, rng);
        const cv::Vec3d f = R.t() * (acceleration_w(t) - g_w) + accel_bias + accel_noise * draw_vec3(n01, rng);
        if (t >= imu_gaps_from_s && std::fmod(t, imu_gap_period_s) < imu_gap_s) continue;
        imu << kOrigin + static_cast<std::int64_t>(std::llround(t * 1e9)) << "," << w[0] << "," << w[1] << "," << w[2] << ","
            << f[0] << "," << f[1] << "," << f[2] << "\n";
      }
    }
    std::ofstream csv(m / "lidar0" / "data.csv");
    csv << "#timestamp [ns],filename\n";
    const double sweep = 1.0 / lidar_rate;
    // LiDAR stamps on its own clock: true time = stamp + shift. Start after the IMU, end before it.
    for (int k = 0;; ++k) {
      const double stamp = 0.2 + k * sweep;
      if (stamp + shift_s + sweep > duration_s - 0.2) break;
      std::vector<std::array<float, 5>> rec;
      rec.reserve(static_cast<std::size_t>(beams * columns));
      for (int c = 0; c < columns; ++c) {
        const double tau = sweep * c / columns;
        cv::Matx33d R_wi;
        cv::Vec3d p_wi;
        pose(stamp + shift_s + tau, &R_wi, &p_wi);
        const cv::Matx33d R_wl = R_wi * R_il;
        const cv::Vec3d o = R_wi * t_il + p_wi;
        const double az = 2 * CV_PI * c / columns;
        for (int b = 0; b < beams; ++b) {
          const double el = (-25.0 + 50.0 * b / (beams - 1)) * CV_PI / 180.0;
          const cv::Vec3d d_l(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
          const double r = cast(o, R_wl * d_l);
          if (r <= 0) continue;
          const cv::Vec3d q = (r + range_noise * n01(rng)) * d_l;
          rec.push_back({static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]), 0.f, static_cast<float>(tau)});
        }
      }
      const std::int64_t ns = kOrigin + static_cast<std::int64_t>(std::llround(stamp * 1e9));
      const std::string name = std::to_string(ns) + ".xyzit";
      std::ofstream(m / "lidar0" / "data" / name, std::ios::binary)
          .write(reinterpret_cast<const char*>(rec.data()), static_cast<std::streamsize>(rec.size() * sizeof(rec[0])));
      csv << ns << "," << name << "\n";
    }
  }
};

}  // namespace mscal::testing

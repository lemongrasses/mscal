#include "gyro_check.hpp"

#include <algorithm>
#include <cmath>

namespace mscal::algorithms::lidar_imu {

AgainstGyro against_gyro(const std::vector<ScanPose>& poses, const camera_imu::GyroSeries& gyro, const cv::Matx33d& R_il, const cv::Vec3d& gyro_bias, double shift_s) {
  constexpr double kDeg = 180.0 / CV_PI;
  AgainstGyro r;
  struct At {  // the turn since the start of an unbroken row of steps, by each of the two, in IMU axes
    double t;
    cv::Matx33d lidar, gyro;
    double turning_deg;
  };
  std::vector<At> row;
  double along = 0, own = 0;
  const auto drift_of_row = [&] {
    for (std::size_t a = 0, b = 0; b + 1 < row.size() || a == 0; ++a) {
      if (row.size() < 2) break;
      while (b + 1 < row.size() && row[b].t - row[a].t < kDriftWindow_s) ++b;
      const cv::Matx33d l = row[a].lidar.t() * row[b].lidar, g = row[a].gyro.t() * row[b].gyro;
      r.drift_deg = std::max(r.drift_deg, cv::norm(log_so3(l.t() * g)) * kDeg - kDriftScale * (row[b].turning_deg - row[a].turning_deg));
    }
    row.clear();
  };
  for (std::size_t k = 1; k < poses.size(); ++k) {
    const double a = poses[k - 1].t + shift_s, b = poses[k].t + shift_s;
    if (!(b > a) || !gyro.covers(a, b)) {
      ++r.without_gyro;
      drift_of_row();
      continue;
    }
    // In pieces of 10 ms or less, so that an axis that moves within a step is followed.
    const int n = std::max(1, static_cast<int>(std::ceil((b - a) / 0.01)));
    cv::Matx33d G = cv::Matx33d::eye();
    double turning = 0;
    for (int i = 0; i < n; ++i) {
      const cv::Vec3d w = (gyro.mean(a + (b - a) * i / n, a + (b - a) * (i + 1) / n) - gyro_bias) * ((b - a) / n);
      G = G * exp_so3(w);
      turning += cv::norm(w) * kDeg;
    }
    const cv::Matx33d L = R_il * (poses[k - 1].R_wl.t() * poses[k].R_wl) * R_il.t();
    const cv::Vec3d g = log_so3(G);
    along += log_so3(L).dot(g);
    own += g.dot(g);
    ++r.steps;
    r.turning_deg += turning;
    if (const double off = cv::norm(log_so3(L.t() * G)) * kDeg; off > r.largest_step_deg) r.largest_step_deg = off, r.largest_step_t = poses[k].t;
    if (row.empty()) row.push_back({poses[k - 1].t, cv::Matx33d::eye(), cv::Matx33d::eye(), 0});
    const At& before = row.back();
    row.push_back({poses[k].t, before.lidar * L, before.gyro * G, before.turning_deg + turning});
  }
  drift_of_row();
  r.share = own > 0 ? along / own : 0;
  return r;
}

}  // namespace mscal::algorithms::lidar_imu

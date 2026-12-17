#include "lever_arm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/calib3d.hpp>

#include "mscal/data/dataset_reader.hpp"  // kImuGapS

namespace mscal::algorithms::camera_imu {
namespace {

cv::Matx33d exp_so3(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}

// IMU pre-integration over [t0, t1] (IMU time), relative to the IMU frame at t0, with the gyro
// bias removed; accelerometer bias kept as a linear term: alpha = a0 - G b, beta = b0 - T b.
struct Preintegrated {
  bool ok = false;
  cv::Vec3d alpha{0, 0, 0}, beta{0, 0, 0};
  cv::Matx33d G = cv::Matx33d::zeros(), T = cv::Matx33d::zeros();
};

ImuSample lerp(const ImuSample& a, const ImuSample& b, double t) {
  const double u = (t - a.t) / (b.t - a.t);
  return {t, a.gyro + u * (b.gyro - a.gyro), a.accel + u * (b.accel - a.accel)};
}

Preintegrated preintegrate(const std::vector<ImuSample>& imu, double t0, double t1, const cv::Vec3d& gyro_bias) {
  Preintegrated p;
  if (imu.size() < 2 || t0 < imu.front().t || t1 > imu.back().t || t1 <= t0 || imu_gap(imu, t0, t1)) return p;
  auto it = std::upper_bound(imu.begin(), imu.end(), t0, [](double v, const ImuSample& s) { return v < s.t; });
  const std::size_t k0 = static_cast<std::size_t>(it - imu.begin());  // first sample after t0
  std::vector<ImuSample> s{lerp(imu[k0 - 1], imu[k0], t0)};
  for (std::size_t k = k0; k < imu.size() && imu[k].t < t1; ++k) s.push_back(imu[k]);
  const auto it1 = std::upper_bound(imu.begin(), imu.end(), t1, [](double v, const ImuSample& q) { return v < q.t; });
  const std::size_t k1 = static_cast<std::size_t>(it1 - imu.begin());
  if (k1 == 0 || k1 >= imu.size()) return p;
  s.push_back(lerp(imu[k1 - 1], imu[k1], t1));
  cv::Matx33d dR = cv::Matx33d::eye();
  for (std::size_t k = 0; k + 1 < s.size(); ++k) {
    const double dt = s[k + 1].t - s[k].t;
    if (dt <= 0) continue;
    const cv::Vec3d w = 0.5 * (s[k].gyro + s[k + 1].gyro) - gyro_bias;
    const cv::Vec3d f = 0.5 * (s[k].accel + s[k + 1].accel);
    const cv::Matx33d Rm = dR * exp_so3(w * (0.5 * dt));
    const cv::Vec3d a = Rm * f;
    p.alpha += p.beta * dt + 0.5 * dt * dt * a;
    p.G += p.T * dt + Rm * (0.5 * dt * dt);
    p.beta += a * dt;
    p.T += Rm * dt;
    dR = dR * exp_so3(w * dt);
  }
  p.ok = true;
  return p;
}

}  // namespace

bool imu_gap(const std::vector<ImuSample>& imu, double t0, double t1) {
  auto it = std::upper_bound(imu.begin(), imu.end(), t0, [](double v, const ImuSample& s) { return v < s.t; });
  if (it == imu.begin()) ++it;
  for (; it != imu.end() && (it - 1)->t < t1; ++it) {
    if (it->t - (it - 1)->t > data::kImuGapS) return true;
  }
  return false;
}

LeverArmEstimate estimate_lever_arm(const std::vector<PoseSample>& poses, const std::vector<ImuSample>& imu,
                                    const cv::Matx33d& R_ci, const cv::Vec3d& gyro_bias, double shift_s,
                                    const LeverArmParams& p) {
  LeverArmEstimate est;
  if (poses.size() < 10 || imu.size() < 20) return est;
  const double W = p.window_s;
  const auto next = [&](std::size_t i) {  // first pose at least W after pose i (within 1.5 W), or npos
    const double target = poses[i].t + W;
    auto it = std::lower_bound(poses.begin() + static_cast<std::ptrdiff_t>(i), poses.end(), target,
                               [](const PoseSample& q, double v) { return q.t < v; });
    if (it == poses.end() || it->t - poses[i].t > 1.5 * W) return poses.size();
    return static_cast<std::size_t>(it - poses.begin());
  };
  const int nx = p.estimate_scale ? 10 : 9;
  std::vector<cv::Matx<double, 3, 10>> A;
  std::vector<cv::Vec3d> b;
  double frame_dt = 0;
  for (std::size_t i = 1; i < poses.size(); ++i) frame_dt += (poses[i].t - poses[i - 1].t) / static_cast<double>(poses.size() - 1);
  for (std::size_t ia = 0; ia < poses.size(); ++ia) {
    const auto& a = poses[ia];
    if (a.t < p.t_min) continue;
    const std::size_t ib = next(ia);
    if (ib >= poses.size()) continue;
    const std::size_t ic = next(ib);
    if (ic >= poses.size() || poses[ic].t > p.t_max) continue;
    const auto& pb = poses[ib];
    const auto& pc = poses[ic];
    const auto ab = preintegrate(imu, a.t + shift_s, pb.t + shift_s, gyro_bias);
    const auto bc = preintegrate(imu, pb.t + shift_s, pc.t + shift_s, gyro_bias);
    if (!ab.ok || !bc.ok) {
      if (a.t + shift_s >= imu.front().t && pc.t + shift_s <= imu.back().t && imu_gap(imu, a.t + shift_s, pc.t + shift_s)) ++est.gap_triples;
      continue;
    }
    const double D1 = pb.t - a.t, D2 = pc.t - pb.t;
    const cv::Matx33d R_tc_a = a.R_ct.t(), R_tc_b = pb.R_ct.t(), R_tc_c = pc.R_ct.t();
    const cv::Matx33d Ra = R_tc_a * R_ci, Rb = R_tc_b * R_ci;
    const cv::Matx33d At = (R_tc_c - R_tc_b) * (1.0 / D2) - (R_tc_b - R_tc_a) * (1.0 / D1);
    const cv::Matx33d Ab = Ra * (ab.T - ab.G * (1.0 / D1)) + Rb * bc.G * (1.0 / D2);
    const cv::Vec3d dpos = (pc.p_tc - pb.p_tc) * (1.0 / D2) - (pb.p_tc - a.p_tc) * (1.0 / D1);
    cv::Vec3d rhs = Ra * (ab.beta - ab.alpha * (1.0 / D1)) + Rb * bc.alpha * (1.0 / D2);
    cv::Matx<double, 3, 10> row = cv::Matx<double, 3, 10>::zeros();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        row(r, c) = At(r, c);
        row(r, 6 + c) = Ab(r, c);
      }
      row(r, 3 + r) = -0.5 * (D1 + D2);
    }
    if (p.estimate_scale) {
      for (int r = 0; r < 3; ++r) row(r, 9) = dpos[r];
    } else {
      rhs -= dpos;
    }
    A.push_back(row);
    b.push_back(rhs);
  }
  est.triples = A.size();
  if (est.triples < kMinTriples) return est;

  // Least squares with outlier rejection (residual norm > 4 x the median).
  std::vector<char> use(A.size(), 1);
  cv::Mat x, N;
  double sigma = 0;
  for (int pass = 0; pass < 3; ++pass) {
    N = cv::Mat::zeros(nx, nx, CV_64F);
    cv::Mat r = cv::Mat::zeros(nx, 1, CV_64F);
    std::size_t n = 0;
    for (std::size_t k = 0; k < A.size(); ++k) {
      if (!use[k]) continue;
      ++n;
      for (int q = 0; q < 3; ++q) {
        for (int i = 0; i < nx; ++i) {
          r.at<double>(i) += A[k](q, i) * b[k][q];
          for (int j = 0; j < nx; ++j) N.at<double>(i, j) += A[k](q, i) * A[k](q, j);
        }
      }
    }
    if (n < kMinTriples || !cv::solve(N, r, x, cv::DECOMP_CHOLESKY)) return est;
    std::vector<double> res(A.size()), inl;
    double ssr = 0;
    for (std::size_t k = 0; k < A.size(); ++k) {
      cv::Vec3d e = -b[k];
      for (int q = 0; q < 3; ++q) {
        for (int i = 0; i < nx; ++i) e[q] += A[k](q, i) * x.at<double>(i);
      }
      res[k] = cv::norm(e);
      if (use[k]) inl.push_back(res[k]), ssr += e.dot(e);
    }
    est.inliers = n;
    sigma = std::sqrt(ssr / std::max(1.0, 3.0 * static_cast<double>(n) - nx));
    std::nth_element(inl.begin(), inl.begin() + static_cast<std::ptrdiff_t>(inl.size() / 2), inl.end());
    const double median = inl[inl.size() / 2];
    for (std::size_t k = 0; k < A.size(); ++k) use[k] = res[k] <= 4.0 * median;
  }
  cv::Mat Ninv;
  if (cv::invert(N, Ninv, cv::DECOMP_CHOLESKY) == 0.0) return est;
  // Triples start at every pose, so neighbouring ones share most of their data: about
  // 2 W / frame_dt of them per independent triple.
  const double overlap = frame_dt > 0 ? std::max(1.0, 2.0 * W / frame_dt) : 1.0;
  for (int r = 0; r < 3; ++r) {
    est.t_ci[r] = x.at<double>(r);
    est.gravity_t[r] = x.at<double>(3 + r);
    est.accel_bias[r] = x.at<double>(6 + r);
    for (int c = 0; c < 3; ++c) est.cov_t(r, c) = Ninv.at<double>(r, c) * sigma * sigma * overlap;
  }
  est.scale = p.estimate_scale ? x.at<double>(9) : 1.0;
  est.residual_rms = sigma;
  est.ok = true;
  return est;
}

std::string lever_arm_failure(const LeverArmEstimate& est, double window_s, const std::string& poses) {
  if (est.triples >= kMinTriples) return "accelerometer fit failed: the motion does not determine the lever arm";
  char b[240];
  std::snprintf(b, sizeof(b), "accelerometer fit failed: only %zu stretches of %.1f s have %s and IMU data throughout (need >= %zu)",
                est.triples, 2 * window_s, poses.c_str(), kMinTriples);
  std::string s = b;
  if (est.gap_triples > 0) s += "; " + std::to_string(est.gap_triples) + " more have an IMU gap within";
  return s;
}

}  // namespace mscal::algorithms::camera_imu

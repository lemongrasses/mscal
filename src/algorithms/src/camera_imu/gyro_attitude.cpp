#include "gyro_attitude.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>

#include "corner_rays.hpp"
#include "mscal/data/dataset_reader.hpp"  // kImuGapS

namespace mscal::algorithms::camera_imu {
namespace {

constexpr double kEndRoomS = 0.15;     // pictures nearer to the ends of the IMU data are left out
constexpr double kGapRoomS = 0.03;     // the same beside an IMU gap: the shift moves while it is fitted
constexpr double kMaxShiftStepS = 0.01;
constexpr int kMinSteps = 5, kMaxSteps = 12;

cv::Matx33d exp_so3(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}
cv::Vec3d log_so3(const cv::Matx33d& R) {
  cv::Vec3d w;
  cv::Rodrigues(R, w);
  return w;
}

double median_of(std::vector<double> v) {
  if (v.empty()) return 0;
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

// The rotation nearest to a sum of rotations.
cv::Matx33d nearest_rotation(const cv::Matx33d& m) {
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(m), w, u, vt);
  cv::Matx33d R = cv::Matx33d(cv::Mat(u * vt));
  if (cv::determinant(R) < 0) {
    u.col(2) *= -1;
    R = cv::Matx33d(cv::Mat(u * vt));
  }
  return R;
}

// L^-1 of a covariance's Cholesky factor: L^-1 r has unit covariance.
bool whitener(const cv::Matx33d& C, cv::Matx33d& W) {
  cv::Matx33d L = cv::Matx33d::zeros();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = C(i, j);
      for (int k = 0; k < j; ++k) s -= L(i, k) * L(j, k);
      if (i == j) {
        if (!(s > 0)) return false;
        L(i, i) = std::sqrt(s);
      } else {
        L(i, j) = s / L(j, j);
      }
    }
  }
  W = cv::Matx33d::zeros();
  for (int c = 0; c < 3; ++c) {
    for (int i = c; i < 3; ++i) {
      double s = i == c ? 1.0 : 0.0;
      for (int k = c; k < i; ++k) s -= L(i, k) * W(k, c);
      W(i, c) = s / L(i, i);
    }
  }
  return true;
}

// Inverse of a symmetric positive matrix, scaled to a unit diagonal first (radians, seconds and metres side by side).
// False where the data do not determine some direction.
bool invert_normal(const cv::Mat& N, cv::Mat& Ninv) {
  const int n = N.rows;
  cv::Mat d(n, 1, CV_64F), S(n, n, CV_64F), w;
  for (int i = 0; i < n; ++i) {
    if (!(N.at<double>(i, i) > 0)) return false;
    d.at<double>(i) = 1.0 / std::sqrt(N.at<double>(i, i));
  }
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) S.at<double>(i, j) = N.at<double>(i, j) * d.at<double>(i) * d.at<double>(j);
  }
  if (cv::invert(S, Ninv, cv::DECOMP_CHOLESKY) == 0.0) return false;
  double largest = 0;  // of the inverse of a unit-diagonal matrix: 1 when nothing is alike, without bound when undetermined
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(Ninv.at<double>(i, i))) return false;
    largest = std::max(largest, Ninv.at<double>(i, i));
  }
  if (largest > 1e11) return false;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) Ninv.at<double>(i, j) *= d.at<double>(i) * d.at<double>(j);
  }
  return true;
}

// Corner residuals [px] of one picture and how they change with the camera's turning and place (camera frame).
struct CornerRow {
  double r;
  cv::Vec3d turn, place;
};
void corner_rows(const std::vector<CornerRay>& rays, double f, const cv::Matx33d& R_tc, const cv::Vec3d& p_tc, std::vector<CornerRow>& out,
                 double* depth = nullptr) {
  out.clear();
  double z = 0;
  for (const auto& c : rays) {
    const cv::Vec3d Y = R_tc.t() * (c.X - p_tc);
    const double k = f / cv::norm(Y);
    z += Y[2];
    for (const auto& e : {c.e1, c.e2}) {
      const cv::Vec3d E = e * k;
      out.push_back({E.dot(Y), Y.cross(E), E});  // d/d(turn) = -E [Y]x = (Y x E)
    }
  }
  if (depth) *depth = rays.empty() ? 0 : z / static_cast<double>(rays.size());
}

// Attitude Q (start of the integration <- IMU) and its integral S at the samples. Across a gap both stand still: what
// comes after belongs to another stretch, with an attitude of its own.
struct Attitude {
  std::vector<cv::Matx33d> Q, S;
};
Attitude integrate(const std::vector<ImuSample>& imu, const cv::Vec3d& bias, bool coning) {
  Attitude a;
  a.Q.resize(imu.size());
  a.S.resize(imu.size());
  a.Q[0] = cv::Matx33d::eye();
  a.S[0] = cv::Matx33d::zeros();
  for (std::size_t k = 0; k + 1 < imu.size(); ++k) {
    const double dt = imu[k + 1].t - imu[k].t;
    if (dt > data::kImuGapS) {
      a.Q[k + 1] = a.Q[k], a.S[k + 1] = a.S[k];
      continue;
    }
    const cv::Vec3d w0 = imu[k].gyro - bias, w1 = imu[k + 1].gyro - bias;
    cv::Vec3d phi = 0.5 * dt * (w0 + w1);
    if (coning) phi += w0.cross(w1) * (dt * dt / 12);
    a.Q[k + 1] = a.Q[k] * exp_so3(phi);
    a.S[k + 1] = a.S[k] + 0.5 * dt * (a.Q[k] + a.Q[k + 1]);
  }
  return a;
}

std::size_t interval_of(const std::vector<ImuSample>& imu, double t) {  // k with t in [t_k, t_k+1)
  const auto it = std::upper_bound(imu.begin(), imu.end(), t, [](double v, const ImuSample& s) { return v < s.t; });
  const auto k = it == imu.begin() ? 0 : static_cast<std::size_t>(it - imu.begin()) - 1;
  return std::min(k, imu.size() - 2);
}

struct AttitudeAt {
  cv::Matx33d Q, S;
  cv::Vec3d rate;
};
AttitudeAt attitude_at(const std::vector<ImuSample>& imu, const Attitude& a, const cv::Vec3d& bias, double t) {
  const std::size_t k = interval_of(imu, t);
  const double h = t - imu[k].t, u = h / (imu[k + 1].t - imu[k].t);
  const cv::Vec3d w = imu[k].gyro + u * (imu[k + 1].gyro - imu[k].gyro);
  AttitudeAt r;
  r.Q = a.Q[k] * exp_so3((0.5 * (imu[k].gyro + w) - bias) * h);
  r.S = a.S[k] + 0.5 * h * (a.Q[k] + r.Q);
  r.rate = w - bias;
  return r;
}

// Pictures of the window and their stretches at a time shift.
void choose_pictures(const GyroAttitudeInput& in, const GyroAttitudeParams& p, double shift, TurnFit& f) {
  f.index.clear();
  f.stretch.clear();
  f.pictures_out = 0;
  std::vector<double> gap_ends;  // IMU time at which the data begin again
  for (std::size_t k = 0; k + 1 < in.imu.size(); ++k) {
    if (in.imu[k + 1].t - in.imu[k].t > data::kImuGapS) gap_ends.push_back(in.imu[k + 1].t);
  }
  std::vector<std::size_t> members;
  std::size_t gap_of = 0;
  double begin = 0;
  auto close = [&] {
    if (members.size() >= kMinStretchPictures) {
      for (const auto i : members) f.index.push_back(i), f.stretch.push_back(f.stretches);
      f.held_s += in.poses[members.back()].t - in.poses[members.front()].t;
      ++f.stretches;
    } else {
      f.pictures_out += members.size();
    }
    members.clear();
  };
  f.stretches = 0;
  f.held_s = 0;
  double first = 0, last = 0;
  bool any = false;
  for (std::size_t i = 0; i < in.poses.size() && i < in.views.size(); ++i) {
    const double t = in.poses[i].t, ti = t + shift;
    if (t < p.t_min || t > p.t_max || ti <= in.imu.front().t + kEndRoomS || ti >= in.imu.back().t - kEndRoomS) continue;
    if (!any) first = t, any = true;
    last = t;
    if (imu_gap(in.imu, ti - kGapRoomS, ti + kGapRoomS)) {
      ++f.pictures_out;
      continue;
    }
    const auto gap = static_cast<std::size_t>(std::upper_bound(gap_ends.begin(), gap_ends.end(), ti) - gap_ends.begin());
    if (!members.empty() && (gap != gap_of || t - begin >= p.stretch_s)) close();
    if (members.empty()) begin = t, gap_of = gap;
    members.push_back(i);
  }
  close();
  f.span_s = last - first;
  f.pictures = f.index.size();
}

}  // namespace

TurnFit fit_turning(const GyroAttitudeInput& in, const GyroAttitudeParams& p) {
  TurnFit f;
  f.R_ci = in.R_ci, f.gyro_bias = in.gyro_bias, f.shift_s = in.shift_s;
  if (in.imu.size() < 20) {
    f.message = "too few IMU samples";
    return f;
  }
  const double focal = 0.5 * (in.cam.fx + in.cam.fy);
  const double floor_var = std::pow(p.attitude_error_deg * CV_PI / 180.0 / kCornerErrorPx, 2);
  std::vector<cv::Matx33d> turn_cov(in.poses.size());  // of a picture's turning, camera frame, per px^2
  std::vector<char> known(in.poses.size(), 0);         // 1: usable, 2: the corners do not fix the pose
  auto covariance = [&](std::size_t i) {
    if (known[i]) return known[i] == 1;
    std::vector<CornerRow> rows;
    corner_rows(corner_rays(in.cam, in.views[i]), focal, in.poses[i].R_ct.t(), in.poses[i].p_tc, rows);
    cv::Mat N = cv::Mat::zeros(6, 6, CV_64F), Ni;
    for (const auto& r : rows) {
      const cv::Matx<double, 6, 1> j(r.turn[0], r.turn[1], r.turn[2], r.place[0], r.place[1], r.place[2]);
      N += cv::Mat(j * j.t());
    }
    known[i] = invert_normal(N, Ni) ? 1 : 2;
    if (known[i] == 1) turn_cov[i] = cv::Matx33d(cv::Mat(Ni(cv::Rect(0, 0, 3, 3)).clone()));
    return known[i] == 1;
  };

  // The pictures and stretches follow from the shift; chosen again if the fit moves it out of the room left for that.
  for (int round = 0; round < 3; ++round) {
    const double chosen_at = f.shift_s;
    choose_pictures(in, p, chosen_at, f);
    if (f.stretches == 0) {
      f.message = "no stretch of the recording has " + std::to_string(kMinStretchPictures) + " pictures of the target and IMU data throughout";
      return f;
    }
    const std::size_t n = f.index.size();
    const int nx = 7 + 3 * static_cast<int>(f.stretches);
    std::vector<cv::Matx33d> R0(f.stretches);
    std::vector<AttitudeAt> at(n);
    std::vector<cv::Matx33d> W(n);
    std::vector<cv::Vec3d> z(n), res(n);
    std::vector<double> weight(n);
    cv::Mat N, Ninv, g;
    bool settled = false;
    for (int step = 0; step < kMaxSteps && !settled; ++step) {
      const Attitude att = integrate(in.imu, f.gyro_bias, p.coning);
      std::vector<cv::Matx33d> A(n), sum(f.stretches, cv::Matx33d::zeros());
      for (std::size_t k = 0; k < n; ++k) {
        const auto& pose = in.poses[f.index[k]];
        at[k] = attitude_at(in.imu, att, f.gyro_bias, pose.t + f.shift_s);
        A[k] = pose.R_ct.t() * f.R_ci * at[k].Q.t();
        sum[f.stretch[k]] += A[k];
      }
      if (step == 0) {
        for (std::size_t s = 0; s < f.stretches; ++s) R0[s] = nearest_rotation(sum[s]);
      }
      std::vector<double> m(n);
      for (std::size_t k = 0; k < n; ++k) {
        const std::size_t i = f.index[k];
        const cv::Matx33d& r0 = R0[f.stretch[k]];
        res[k] = log_so3(r0.t() * A[k]);
        const cv::Matx33d F = r0.t() * in.poses[i].R_ct.t();
        const bool usable = covariance(i) && whitener(F * turn_cov[i] * F.t() + cv::Matx33d::eye() * floor_var, W[k]);
        if (!usable) W[k] = cv::Matx33d::zeros();
        z[k] = W[k] * res[k];
        m[k] = usable ? cv::norm(z[k]) / std::sqrt(3.0) : std::numeric_limits<double>::infinity();
      }
      f.sigma = median_of(m) / 0.888;  // the median of |z| / sqrt(3) for errors of size 1
      if (!std::isfinite(f.sigma)) {
        f.message = "the corners do not fix the pose of the pictures";
        return f;
      }
      N = cv::Mat::zeros(nx, nx, CV_64F);
      g = cv::Mat::zeros(nx, 1, CV_64F);
      f.inliers = f.beyond_6_sigma = 0;
      for (std::size_t k = 0; k < n; ++k) {
        weight[k] = m[k] > 2 * f.sigma ? 2 * f.sigma / m[k] : 1.0;
        if (!std::isfinite(m[k])) {
          weight[k] = 0;
        } else if (p.leave_out_beyond_6_sigma && m[k] > 6 * f.sigma) {
          weight[k] = 0;
          ++f.beyond_6_sigma;
        }
        if (weight[k] <= 0) continue;
        ++f.inliers;
        const cv::Vec3d ws = W[k] * (at[k].Q * at[k].rate) * -1.0;
        const cv::Matx33d wq = W[k] * at[k].Q, wb = W[k] * at[k].S;
        cv::Matx<double, 3, 10> J;
        int col[10];
        for (int c = 0; c < 10; ++c) {
          col[c] = c < 7 ? c : 7 + 3 * static_cast<int>(f.stretch[k]) + (c - 7);
          for (int r = 0; r < 3; ++r) J(r, c) = c < 3 ? wq(r, c) : c < 6 ? wb(r, c - 3) : c == 6 ? ws[r] : -W[k](r, c - 7);
        }
        for (int a = 0; a < 10; ++a) {
          for (int r = 0; r < 3; ++r) g.at<double>(col[a]) += weight[k] * J(r, a) * z[k][r];
          for (int b = 0; b < 10; ++b) {
            double s = 0;
            for (int r = 0; r < 3; ++r) s += J(r, a) * J(r, b);
            N.at<double>(col[a], col[b]) += weight[k] * s;
          }
        }
      }
      if (!invert_normal(N, Ninv)) {
        f.message = "the turning does not determine the rotation between camera and IMU: turn the rig about more than one axis";
        return f;
      }
      const cv::Mat dx = -Ninv * g;
      const cv::Vec3d a(dx.at<double>(0), dx.at<double>(1), dx.at<double>(2));
      const double ds = std::clamp(dx.at<double>(6), -kMaxShiftStepS, kMaxShiftStepS);
      f.R_ci = f.R_ci * exp_so3(a);
      for (int c = 0; c < 3; ++c) f.gyro_bias[c] += dx.at<double>(3 + c);
      f.shift_s += ds;
      for (std::size_t s = 0; s < f.stretches; ++s) {
        const int c = 7 + 3 * static_cast<int>(s);
        R0[s] = R0[s] * exp_so3({dx.at<double>(c), dx.at<double>(c + 1), dx.at<double>(c + 2)});
      }
      settled = step + 1 >= kMinSteps && std::max({std::abs(a[0]), std::abs(a[1]), std::abs(a[2])}) < 1e-7 && std::abs(dx.at<double>(6)) < 1e-7;
    }
    if (std::abs(f.shift_s - chosen_at) > 0.5 * kGapRoomS && round < 2) continue;

    // Stated uncertainty: neighbouring pictures err alike, so from the scatter of groups of 1 s; at least the plain one.
    cv::Matx<double, 7, 7> meat = cv::Matx<double, 7, 7>::zeros();
    cv::Mat group = cv::Mat::zeros(nx, 1, CV_64F);
    const double t0 = in.poses[f.index.front()].t;
    auto add_group = [&] {
      const cv::Mat y = Ninv.rowRange(0, 7) * group;
      for (int a = 0; a < 7; ++a) {
        for (int b = 0; b < 7; ++b) meat(a, b) += y.at<double>(a) * y.at<double>(b);
      }
      group = cv::Mat::zeros(nx, 1, CV_64F);
    };
    for (std::size_t k = 0; k < n; ++k) {
      if (k > 0 && std::floor(in.poses[f.index[k]].t - t0) != std::floor(in.poses[f.index[k - 1]].t - t0)) add_group();
      if (weight[k] <= 0) continue;
      const cv::Vec3d wz = W[k].t() * z[k] * weight[k];
      const cv::Vec3d gq = at[k].Q.t() * wz, gb = at[k].S.t() * wz;
      for (int c = 0; c < 3; ++c) {
        group.at<double>(c) += gq[c];
        group.at<double>(3 + c) += gb[c];
        group.at<double>(7 + 3 * static_cast<int>(f.stretch[k]) + c) -= wz[c];
      }
      group.at<double>(6) -= (at[k].Q * at[k].rate).dot(wz);
    }
    add_group();
    auto stated = [&](int c) { return std::sqrt(std::max(meat(c, c), Ninv.at<double>(c, c) * f.sigma * f.sigma)); };
    f.rotation_std_rad = {stated(0), stated(1), stated(2)};
    f.shift_std_s = stated(6);
    std::vector<double> deg;
    for (std::size_t k = 0; k < n; ++k) deg.push_back(cv::norm(res[k]) * 180.0 / CV_PI);
    f.median_error_deg = median_of(deg);

    // The attitude of every picture from the gyro, and how much it turned.
    const Attitude att = integrate(in.imu, f.gyro_bias, p.coning);
    cv::Matx33d second = cv::Matx33d::zeros();
    double seconds = 0;
    for (std::size_t k = 0; k < n; ++k) {
      f.R_ti.push_back(R0[f.stretch[k]] * attitude_at(in.imu, att, f.gyro_bias, in.poses[f.index[k]].t + f.shift_s).Q);
      f.R_ts.push_back(R0[f.stretch[k]]);
    }
    for (std::size_t a = 0; a < n;) {
      std::size_t b = a;
      while (b + 1 < n && f.stretch[b + 1] == f.stretch[a]) ++b;
      const std::size_t k0 = interval_of(in.imu, in.poses[f.index[a]].t + f.shift_s), k1 = interval_of(in.imu, in.poses[f.index[b]].t + f.shift_s);
      for (std::size_t k = k0; k < k1; ++k) {
        const double dt = in.imu[k + 1].t - in.imu[k].t;
        const cv::Vec3d w = 0.5 * (in.imu[k].gyro + in.imu[k + 1].gyro) - f.gyro_bias;
        second += w * w.t() * dt;
        seconds += dt;
      }
      a = b + 1;
    }
    if (seconds > 0) {
      cv::Mat e;
      cv::eigen(cv::Mat(second * (1.0 / seconds)), e);
      for (int c = 0; c < 3; ++c) f.excitation[c] = std::sqrt(std::max(e.at<double>(2 - c), 0.0));
    }
    f.ok = true;
    return f;
  }
  return f;  // not reached: the last round always returns
}

std::string left_out_note(const TurnFit& f, const GyroAttitudeParams& p) {
  return p.leave_out_beyond_6_sigma ? "; " + std::to_string(f.beyond_6_sigma) + " pictures beyond 6 sigma left out" : "";
}

std::vector<CameraPlace> camera_places(const GyroAttitudeInput& in, const TurnFit& turn) {
  const double focal = 0.5 * (in.cam.fx + in.cam.fy);
  std::vector<CameraPlace> out(turn.index.size());
  std::vector<CornerRow> rows;
  std::vector<double> size;
  for (std::size_t k = 0; k < out.size(); ++k) {
    const std::size_t i = turn.index[k];
    const cv::Matx33d R_tc = turn.R_ti[k] * turn.R_ci.t();
    const auto rays = corner_rays(in.cam, in.views[i]);
    CameraPlace& c = out[k];
    c.p_tc = in.poses[i].p_tc;
    c.cov = cv::Matx33d::eye() * 1e6;  // unless solved: counts for nothing
    for (int step = 0; step < 3; ++step) {
      corner_rows(rays, focal, R_tc, c.p_tc, rows);
      size.clear();
      for (const auto& r : rows) size.push_back(std::abs(r.r));
      const double limit = 3 * median_of(size);
      cv::Matx33d H = cv::Matx33d::zeros();
      cv::Vec3d g{0, 0, 0};
      for (const auto& r : rows) {
        const cv::Vec3d j = R_tc * r.place * -1.0;
        const double w = std::abs(r.r) > limit ? limit / std::abs(r.r) : 1.0;
        H += j * j.t() * w;
        g += j * (w * r.r);
      }
      bool solved = false;
      const cv::Matx33d Hi = H.inv(cv::DECOMP_CHOLESKY, &solved);
      if (!solved) break;
      c.p_tc -= Hi * g;
      c.cov = Hi;
    }
    corner_rows(rays, focal, R_tc, c.p_tc, rows, &c.depth_m);
    double ss = 0;
    for (const auto& r : rows) ss += r.r * r.r;
    c.rms_px = rows.empty() ? 0 : std::sqrt(ss / static_cast<double>(rows.size()));
  }
  return out;
}

GyroLeverArm fit_lever_arm(const GyroAttitudeInput& in, const TurnFit& turn, const std::vector<CameraPlace>& places, const GyroAttitudeParams& p) {
  GyroLeverArm est;
  if (!turn.ok || places.size() != turn.index.size() || places.size() < 10) return est;
  const auto& imu = in.imu;
  const std::size_t n = places.size();
  // Once over the recording, in the axes of the gyro's integration: specific force (velocity V, path P) and attitude (S, its integral G).
  const Attitude att = integrate(imu, turn.gyro_bias, p.coning);
  std::vector<cv::Vec3d> F(imu.size()), V(imu.size(), cv::Vec3d(0, 0, 0)), P(imu.size(), cv::Vec3d(0, 0, 0));
  std::vector<cv::Matx33d> G(imu.size(), cv::Matx33d::zeros());
  for (std::size_t k = 0; k < imu.size(); ++k) F[k] = att.Q[k] * imu[k].accel;
  for (std::size_t k = 0; k + 1 < imu.size(); ++k) {
    const double dt = imu[k + 1].t - imu[k].t;
    if (dt > data::kImuGapS) {  // stands still, as the attitude; no triple reaches across
      V[k + 1] = V[k], P[k + 1] = P[k], G[k + 1] = G[k];
      continue;
    }
    V[k + 1] = V[k] + 0.5 * dt * (F[k] + F[k + 1]);
    P[k + 1] = P[k] + dt * V[k] + (dt * dt / 6) * (2 * F[k] + F[k + 1]);
    G[k + 1] = G[k] + dt * att.S[k] + (dt * dt / 6) * (2 * att.Q[k] + att.Q[k + 1]);
  }
  std::vector<cv::Vec3d> Pq(n);
  std::vector<cv::Matx33d> Gq(n), R_tc(n);
  std::vector<double> t(n);
  for (std::size_t i = 0; i < n; ++i) {
    t[i] = in.poses[turn.index[i]].t;
    const double ti = t[i] + turn.shift_s;
    const std::size_t k = interval_of(imu, ti);
    const double h = ti - imu[k].t, u = h / (imu[k + 1].t - imu[k].t);
    const cv::Vec3d f = F[k] + u * (F[k + 1] - F[k]);
    const cv::Matx33d q = att.Q[k] + u * (att.Q[k + 1] - att.Q[k]);
    Pq[i] = P[k] + h * V[k] + (h * h / 6) * (2 * F[k] + f);
    Gq[i] = G[k] + h * att.S[k] + (h * h / 6) * (2 * att.Q[k] + q);
    R_tc[i] = turn.R_ti[i] * turn.R_ci.t();
  }

  constexpr int kMax = 11;
  using Row = cv::Matx<double, 3, kMax>;
  struct Triple {
    double t;
    cv::Matx33d W;
    Row A;               // t_ci, g, accelerometer bias, focal length, board size
    cv::Vec3d acc, dp;   // measured by the accelerometer; by the camera
  };
  std::vector<Triple> triples;
  const double W = p.window_s, floor_var = std::pow(p.velocity_error_m_s / kCornerErrorPx, 2);
  const auto next = [&](std::size_t i) {  // the first at least W after i, less than 1.5 W; or n
    const auto it = std::lower_bound(t.begin() + static_cast<std::ptrdiff_t>(i), t.end(), t[i] + W - 1e-9);
    const auto j = static_cast<std::size_t>(it - t.begin());
    return j < n && t[j] - t[i] < 1.5 * W ? j : n;
  };
  for (std::size_t a = 0; a < n; ++a) {
    const std::size_t b = next(a);
    if (b >= n) continue;
    const std::size_t c = next(b);
    if (c >= n) continue;
    if (turn.stretch[a] != turn.stretch[c]) {
      if (imu_gap(imu, t[a] + turn.shift_s, t[c] + turn.shift_s)) ++est.gap_triples;
      continue;
    }
    const double d1 = 1 / (t[b] - t[a]), d2 = 1 / (t[c] - t[b]);
    const cv::Matx33d& R0 = turn.R_ts[a];
    auto second = [&](const auto& ya, const auto& yb, const auto& yc) { return (yc - yb) * d2 - (yb - ya) * d1; };
    Triple q;
    q.t = t[a];
    q.acc = R0 * second(Pq[a], Pq[b], Pq[c]);
    q.dp = second(places[a].p_tc, places[b].p_tc, places[c].p_tc);
    if (!whitener(places[a].cov * (d1 * d1) + places[b].cov * ((d1 + d2) * (d1 + d2)) + places[c].cov * (d2 * d2) + cv::Matx33d::eye() * floor_var, q.W)) continue;
    const cv::Matx33d At = second(R_tc[a], R_tc[b], R_tc[c]), Ab = R0 * second(Gq[a], Gq[b], Gq[c]);
    // A focal length too long by a part e puts the camera farther along its view by e times the distance.
    const auto along = [&](std::size_t i) { return cv::Vec3d(R_tc[i](0, 2), R_tc[i](1, 2), R_tc[i](2, 2)) * -places[i].depth_m; };
    const cv::Vec3d zf = second(along(a), along(b), along(c));
    q.A = Row::zeros();
    for (int r = 0; r < 3; ++r) {
      for (int j = 0; j < 3; ++j) q.A(r, j) = At(r, j), q.A(r, 6 + j) = Ab(r, j);
      q.A(r, 3 + r) = -0.5 * (t[c] - t[a]);
      q.A(r, 9) = -zf[r];
      q.A(r, 10) = -q.dp[r];
    }
    triples.push_back(q);
  }
  est.triples = triples.size();
  if (est.triples < kMinTriples) return est;

  const double span = std::max(t.back() - t.front(), 1e-9);
  const double overlap = std::max(1.0, 2 * W * static_cast<double>(n) / span);  // triples begin at every picture and share most of their data
  struct Solution {
    bool ok = false;
    std::vector<double> x, var;
    double corr_last = 0, rms = 0;
    std::size_t inliers = 0;
  };
  // `scale`: one more unknown on the camera's path. `sizes`: focal length and board size.
  auto solve = [&](bool scale, bool sizes) {
    Solution s;
    const int nx = sizes ? 11 : scale ? 10 : 9;
    std::vector<Row> A(triples.size());
    std::vector<cv::Vec3d> y(triples.size()), e(triples.size());
    for (std::size_t k = 0; k < triples.size(); ++k) {
      const auto& q = triples[k];
      Row a = q.A;
      if (scale) {
        for (int r = 0; r < 3; ++r) a(r, 9) = q.dp[r];
      }
      A[k] = q.W * a;
      y[k] = q.W * (scale ? q.acc : q.acc - q.dp);
    }
    std::vector<double> w(triples.size(), 1.0), m(triples.size());
    cv::Mat Ninv, x;
    double ssr = 0;
    cv::Mat last;
    for (int round = 0; round < 60; ++round) {
      cv::Mat N = cv::Mat::zeros(nx, nx, CV_64F), g = cv::Mat::zeros(nx, 1, CV_64F);
      for (std::size_t k = 0; k < A.size(); ++k) {
        for (int r = 0; r < 3; ++r) {
          for (int i = 0; i < nx; ++i) {
            g.at<double>(i) += w[k] * A[k](r, i) * y[k][r];
            for (int j = 0; j < nx; ++j) N.at<double>(i, j) += w[k] * A[k](r, i) * A[k](r, j);
          }
        }
      }
      if (!invert_normal(N, Ninv)) return s;
      x = Ninv * g;
      if (!last.empty() && cv::norm(x - last, cv::NORM_INF) < 1e-9) round = 60;  // settled: this is the last round
      last = x.clone();
      ssr = 0;
      s.inliers = 0;
      double plain = 0;
      for (std::size_t k = 0; k < A.size(); ++k) {
        e[k] = -y[k];
        for (int r = 0; r < 3; ++r) {
          for (int i = 0; i < nx; ++i) e[k][r] += A[k](r, i) * x.at<double>(i);
        }
        m[k] = cv::norm(e[k]);
      }
      const double med = median_of(m);
      for (std::size_t k = 0; k < A.size(); ++k) {
        // Weighed down, never left out: with a limit beyond which a triple does not count, two answers millimetres apart
        // can both hold, and a rotation turned by 0.05 deg decides between them (6 mm on TUM-VI).
        w[k] = m[k] > 1.5 * med ? 1.5 * med / m[k] : 1.0;
        if (w[k] == 1.0) ++s.inliers;
        ssr += w[k] * m[k] * m[k];
        const cv::Vec3d raw = triples[k].W.inv() * e[k];
        plain += w[k] * raw.dot(raw);
      }
      s.rms = std::sqrt(plain / std::max(1.0, 3.0 * static_cast<double>(A.size()) - nx));
    }
    const double s2 = ssr / std::max(1.0, 3.0 * static_cast<double>(A.size()) - nx);
    cv::Mat meat = cv::Mat::zeros(nx, nx, CV_64F), group = cv::Mat::zeros(nx, 1, CV_64F);
    auto add_group = [&] {
      const cv::Mat v = Ninv * group;
      meat += v * v.t();
      group = cv::Mat::zeros(nx, 1, CV_64F);
    };
    for (std::size_t k = 0; k < A.size(); ++k) {
      if (k > 0 && std::floor((triples[k].t - triples[0].t) / 2) != std::floor((triples[k - 1].t - triples[0].t) / 2)) add_group();
      for (int i = 0; i < nx; ++i) {
        for (int r = 0; r < 3; ++r) group.at<double>(i) += w[k] * A[k](r, i) * e[k][r];
      }
    }
    add_group();
    for (int i = 0; i < nx; ++i) {
      s.x.push_back(x.at<double>(i));
      s.var.push_back(std::max(meat.at<double>(i, i), Ninv.at<double>(i, i) * s2 * overlap));
    }
    if (nx == 11) s.corr_last = meat.at<double>(9, 10) / std::sqrt(std::max(meat.at<double>(9, 9) * meat.at<double>(10, 10), 1e-300));
    s.ok = true;
    return s;
  };

  const auto main = solve(false, false);
  if (!main.ok) return est;
  for (std::size_t c = 0; c < 3; ++c) {
    est.t_ci[static_cast<int>(c)] = main.x[c];
    est.gravity_t[static_cast<int>(c)] = main.x[3 + c];
    est.accel_bias[static_cast<int>(c)] = main.x[6 + c];
    est.t_std[static_cast<int>(c)] = std::sqrt(main.var[c]);
  }
  est.residual_rms = main.rms;
  est.inliers = main.inliers;
  if (const auto s = solve(true, false); s.ok) est.scale_ok = true, est.scale = s.x[9];
  if (const auto s = solve(false, true); s.ok) {
    est.size_ok = true;
    est.focal_error = s.x[9], est.board_error = s.x[10];
    est.focal_std = std::sqrt(s.var[9]), est.board_std = std::sqrt(s.var[10]);
    est.focal_board_corr = s.corr_last;
  }
  est.ok = true;
  return est;
}

}  // namespace mscal::algorithms::camera_imu

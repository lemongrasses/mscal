#include "vi_refine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <opencv2/calib3d.hpp>

#ifdef MSCAL_HAVE_CERES
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#endif

namespace mscal::algorithms::camera_imu {

#ifndef MSCAL_HAVE_CERES

bool vi_refine_available() { return false; }
ViRefineResult refine_camera_imu(const ViRefineInput&, const ViRefineOptions&) {
  ViRefineResult r;
  r.message = "built without Ceres (MSCAL_WITH_CERES=OFF)";
  return r;
}

#else

namespace {

namespace ci = camera_intrinsics;
using Mat9 = cv::Matx<double, 9, 9>;

cv::Matx33d expm(const cv::Vec3d& w) {
  cv::Matx33d R;
  cv::Rodrigues(w, R);
  return R;
}
cv::Matx33d skew(const cv::Vec3d& v) { return {0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0}; }

// Unit ray of a pixel under the fixed intrinsics.
cv::Vec3d bearing(const ci::CameraModel& cam, const cv::Point2f& px) {
  if (cam.is_fisheye()) {
    const double mx = (px.x - cam.cx) / cam.fx, my = (px.y - cam.cy) / cam.fy, td = std::hypot(mx, my);
    if (td < 1e-12) return {0, 0, 1};
    const auto k = [&](std::size_t i) { return i < cam.dist.size() ? cam.dist[i] : 0.0; };
    double th = td;
    for (int it = 0; it < 20; ++it) {  // theta (1 + k1 theta^2 + ...) = theta_d
      const double t2 = th * th;
      const double f = th * (1 + t2 * (k(0) + t2 * (k(1) + t2 * (k(2) + t2 * k(3))))) - td;
      const double df = 1 + t2 * (3 * k(0) + t2 * (5 * k(1) + t2 * (7 * k(2) + t2 * 9 * k(3))));
      th -= f / df;
    }
    const double s = std::sin(th) / td;
    return {mx * s, my * s, std::cos(th)};
  }
  std::vector<cv::Point2f> in{px}, out;
  cv::undistortPoints(in, out, cv::Mat(cam.K()), cv::Mat(cam.opencv_radtan()), cv::noArray(), cv::noArray(),
                          cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-12));
  const cv::Vec3d b(out[0].x, out[0].y, 1.0);
  return b * (1.0 / cv::norm(b));
}

// IMU samples interpolated (linearly) at t.
ImuSample sample_at(const std::vector<ImuSample>& imu, double t) {
  auto it = std::lower_bound(imu.begin(), imu.end(), t, [](const ImuSample& s, double v) { return s.t < v; });
  if (it == imu.begin()) return imu.front();
  if (it == imu.end()) return imu.back();
  const auto& b = *it;
  const auto& a = *(it - 1);
  const double u = (t - a.t) / std::max(b.t - a.t, 1e-12);
  return {t, a.gyro + (b.gyro - a.gyro) * u, a.accel + (b.accel - a.accel) * u};
}

struct Preint {
  bool ok = false;
  double dt = 0;
  cv::Matx33d dR = cv::Matx33d::eye();
  cv::Vec3d dv{0, 0, 0}, dp{0, 0, 0};
  cv::Matx33d JRg = cv::Matx33d::zeros(), Jvg = cv::Matx33d::zeros(), Jva = cv::Matx33d::zeros(),
              Jpg = cv::Matx33d::zeros(), Jpa = cv::Matx33d::zeros();
  Mat9 cov_g = Mat9::zeros(), cov_a = Mat9::zeros();  // unit noise densities (gyro / accel parts)
  cv::Vec3d bg0, ba0;
};

// Pre-integration over [t0, t1] (IMU time) with biases bg, ba; trapezoidal samples. Residual order:
// rotation, velocity, position.
Preint preintegrate(const std::vector<ImuSample>& imu, double t0, double t1, const cv::Vec3d& bg, const cv::Vec3d& ba) {
  Preint P;
  P.bg0 = bg, P.ba0 = ba;
  if (imu.empty() || t0 < imu.front().t || t1 > imu.back().t || t1 <= t0) return P;
  std::vector<ImuSample> s{sample_at(imu, t0)};
  auto it = std::upper_bound(imu.begin(), imu.end(), t0, [](double v, const ImuSample& x) { return v < x.t; });
  for (; it != imu.end() && it->t < t1; ++it) s.push_back(*it);
  s.push_back(sample_at(imu, t1));
  const cv::Matx33d I = cv::Matx33d::eye();
  for (std::size_t k = 0; k + 1 < s.size(); ++k) {
    const double dt = s[k + 1].t - s[k].t;
    if (dt <= 0) continue;
    if (dt > 0.05) return P;  // IMU gap
    const cv::Vec3d w = 0.5 * (s[k].gyro + s[k + 1].gyro) - bg;
    const cv::Vec3d a = 0.5 * (s[k].accel + s[k + 1].accel) - ba;
    const cv::Matx33d dRk = expm(w * dt);
    const cv::Matx33d Ra = P.dR * skew(a);
    // Covariance (states rotation, velocity, position): x' = A x + B n, n of density 1.
    Mat9 A = Mat9::eye();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        A(r, c) = dRk(c, r);
        A(3 + r, c) = -Ra(r, c) * dt;
        A(6 + r, c) = -0.5 * Ra(r, c) * dt * dt;
        A(6 + r, 3 + c) = (r == c) ? dt : 0.0;
      }
    }
    cv::Matx<double, 9, 3> Bg = cv::Matx<double, 9, 3>::zeros(), Ba = cv::Matx<double, 9, 3>::zeros();
    for (int r = 0; r < 3; ++r) {
      Bg(r, r) = dt;
      for (int c = 0; c < 3; ++c) {
        Ba(3 + r, c) = P.dR(r, c) * dt;
        Ba(6 + r, c) = 0.5 * P.dR(r, c) * dt * dt;
      }
    }
    P.cov_g = A * P.cov_g * A.t() + Bg * Bg.t() * (1.0 / dt);
    P.cov_a = A * P.cov_a * A.t() + Ba * Ba.t() * (1.0 / dt);
    // Bias Jacobians (old values on the right).
    P.Jpa = P.Jpa + P.Jva * dt - 0.5 * P.dR * dt * dt;
    P.Jpg = P.Jpg + P.Jvg * dt - 0.5 * Ra * P.JRg * dt * dt;
    P.Jva = P.Jva - P.dR * dt;
    P.Jvg = P.Jvg - Ra * P.JRg * dt;
    P.JRg = dRk.t() * P.JRg - I * dt;
    P.dp += P.dv * dt + 0.5 * (P.dR * a) * dt * dt;
    P.dv += (P.dR * a) * dt;
    P.dR = P.dR * dRk;
  }
  P.dt = t1 - t0;
  P.ok = true;
  return P;
}

// ---- templated small-matrix helpers (row-major 3x3)
template <typename T>
void exp_r(const T* w, T* R) {
  ceres::AngleAxisToRotationMatrix(w, ceres::RowMajorAdapter3x3(R));
}
template <typename T>
void log_r(const T* R, T* w) {
  ceres::RotationMatrixToAngleAxis(ceres::RowMajorAdapter3x3(R), w);
}
template <typename A, typename B, typename C>
void mul(const A* a, const B* b, C* c) {  // c = a b
  for (int r = 0; r < 3; ++r) {
    for (int k = 0; k < 3; ++k) c[3 * r + k] = a[3 * r] * b[k] + a[3 * r + 1] * b[3 + k] + a[3 * r + 2] * b[6 + k];
  }
}
template <typename A, typename B, typename C>
void mul_tn(const A* a, const B* b, C* c) {  // c = a^T b
  for (int r = 0; r < 3; ++r) {
    for (int k = 0; k < 3; ++k) c[3 * r + k] = a[r] * b[k] + a[3 + r] * b[3 + k] + a[6 + r] * b[6 + k];
  }
}
template <typename A, typename X, typename Y>
void mulv(const A* a, const X* x, Y* y) {
  for (int r = 0; r < 3; ++r) y[r] = a[3 * r] * x[0] + a[3 * r + 1] * x[1] + a[3 * r + 2] * x[2];
}
template <typename A, typename X, typename Y>
void mulv_t(const A* a, const X* x, Y* y) {  // y = a^T x
  for (int r = 0; r < 3; ++r) y[r] = a[r] * x[0] + a[3 + r] * x[1] + a[6 + r] * x[2];
}
void flat(const cv::Matx33d& m, double* o) {
  for (int i = 0; i < 9; ++i) o[i] = m.val[i];
}

// Corner: predicted vs observed bearing on the tangent plane of the observed ray, x focal length.
struct ReprojCost {
  double X[3], e1[3], e2[3], f, omega[3], Ri0[9], Rci0[9];
  template <typename T>
  bool operator()(const T* dRi, const T* p, const T* v, const T* dRci, const T* tci, const T* ds, T* res) const {
    T E[9], Ri[9], Rr[9], R[9], w[3], Ec[9], Rci[9];
    exp_r(dRi, E);
    mul(Ri0, E, Ri);
    for (int k = 0; k < 3; ++k) w[k] = T(omega[k]) * ds[0];
    exp_r(w, Rr);
    mul(Ri, Rr, R);  // IMU orientation at the exposure
    T d[3], Xi[3], Xc[3];
    for (int k = 0; k < 3; ++k) d[k] = T(X[k]) - (p[k] + v[k] * ds[0]);
    mulv_t(R, d, Xi);
    exp_r(dRci, Ec);
    mul(Rci0, Ec, Rci);
    mulv(Rci, Xi, Xc);
    for (int k = 0; k < 3; ++k) Xc[k] += tci[k];
    const T n = ceres::sqrt(Xc[0] * Xc[0] + Xc[1] * Xc[1] + Xc[2] * Xc[2]);
    res[0] = T(f) * (T(e1[0]) * Xc[0] + T(e1[1]) * Xc[1] + T(e1[2]) * Xc[2]) / n;
    res[1] = T(f) * (T(e2[0]) * Xc[0] + T(e2[1]) * Xc[1] + T(e2[2]) * Xc[2]) / n;
    return true;
  }
};

struct ImuCost {
  double dt, Ri0[9], Rj0[9], dR[9], dv[3], dp[3], JRg[9], Jvg[9], Jva[9], Jpg[9], Jpa[9], bg0[3], ba0[3], L[81];
  template <typename T>
  bool operator()(const T* dRi, const T* pi, const T* vi, const T* dRj, const T* pj, const T* vj, const T* bg,
                  const T* ba, const T* g, T* res) const {
    T E[9], Ri[9], Rj[9];
    exp_r(dRi, E);
    mul(Ri0, E, Ri);
    exp_r(dRj, E);
    mul(Rj0, E, Rj);
    T dbg[3], dba[3];
    for (int k = 0; k < 3; ++k) dbg[k] = bg[k] - T(bg0[k]), dba[k] = ba[k] - T(ba0[k]);
    T c[3], C[9], dRc[9], A[9], B[9], r[9];
    mulv(JRg, dbg, c);
    exp_r(c, C);
    mul(dR, C, dRc);
    mul_tn(Ri, Rj, A);   // Ri^T Rj
    mul_tn(dRc, A, B);   // dRc^T Ri^T Rj
    log_r(B, r);
    T x[3], y[3], t1[3], t2[3];
    for (int k = 0; k < 3; ++k) x[k] = vj[k] - vi[k] - g[k] * T(dt);
    mulv_t(Ri, x, y);
    mulv(Jvg, dbg, t1);
    mulv(Jva, dba, t2);
    for (int k = 0; k < 3; ++k) r[3 + k] = y[k] - (T(dv[k]) + t1[k] + t2[k]);
    for (int k = 0; k < 3; ++k) x[k] = pj[k] - pi[k] - vi[k] * T(dt) - T(0.5) * g[k] * T(dt * dt);
    mulv_t(Ri, x, y);
    mulv(Jpg, dbg, t1);
    mulv(Jpa, dba, t2);
    for (int k = 0; k < 3; ++k) r[6 + k] = y[k] - (T(dp[k]) + t1[k] + t2[k]);
    for (int a = 0; a < 9; ++a) {
      res[a] = T(0);
      for (int b = 0; b < 9; ++b) res[a] += T(L[9 * a + b]) * r[b];
    }
    return true;
  }
};

// Upper-triangular square root of the information: L^T L = cov^-1.
bool sqrt_information(const Mat9& cov, double* L) {
  cv::Mat C(cov), Ci;
  C += cv::Mat::eye(9, 9, CV_64F) * 1e-18;
  if (cv::invert(C, Ci, cv::DECOMP_CHOLESKY) == 0) return false;
  cv::Mat U = Ci.clone();
  // Cholesky (lower) of Ci, then L = lower^T.
  cv::Mat low = cv::Mat::zeros(9, 9, CV_64F);
  for (int i = 0; i < 9; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = U.at<double>(i, j);
      for (int k = 0; k < j; ++k) s -= low.at<double>(i, k) * low.at<double>(j, k);
      if (i == j) {
        if (s <= 0) return false;
        low.at<double>(i, i) = std::sqrt(s);
      } else {
        low.at<double>(i, j) = s / low.at<double>(j, j);
      }
    }
  }
  for (int a = 0; a < 9; ++a) {
    for (int b = 0; b < 9; ++b) L[9 * a + b] = low.at<double>(b, a);
  }
  return true;
}

}  // namespace

bool vi_refine_available() { return true; }

ViRefineResult refine_camera_imu(const ViRefineInput& in, const ViRefineOptions& opt) {
  ViRefineResult out;
  const auto t_start = std::chrono::steady_clock::now();
  // Frames in the window, linked to a neighbour by the IMU.
  std::vector<std::size_t> idx;
  for (std::size_t k = 0; k < in.poses.size(); ++k) {
    if (in.poses[k].t >= in.t_min && in.poses[k].t <= in.t_max && k < in.views.size()) idx.push_back(k);
  }
  if (idx.size() < 20) {
    out.message = "fewer than 20 posed frames in the window";
    return out;
  }
  const std::size_t n = idx.size();
  // States (IMU in the target frame at camera time + shift0).
  cv::Matx33d R_ci = in.R_ci;
  cv::Vec3d t_ci = in.t_ci, bg = in.gyro_bias, ba = in.accel_bias, g = in.gravity_t;
  double shift = in.shift_s;
  std::vector<cv::Matx33d> R(n);
  std::vector<cv::Vec3d> p(n), v(n, cv::Vec3d(0, 0, 0));
  for (std::size_t i = 0; i < n; ++i) {
    const auto& ps = in.poses[idx[i]];
    const cv::Matx33d R_tc = ps.R_ct.t();
    R[i] = R_tc * R_ci;
    p[i] = ps.p_tc + R_tc * t_ci;
  }
  std::vector<char> link(n, 0);  // link[i]: frame i and i+1 connected
  for (std::size_t i = 0; i + 1 < n; ++i) link[i] = (in.poses[idx[i + 1]].t - in.poses[idx[i]].t) <= opt.max_gap_s;
  for (std::size_t i = 0; i < n; ++i) {  // velocities by central differences within linked runs
    const bool l = i > 0 && link[i - 1], r = i + 1 < n && link[i];
    const std::size_t a = l ? i - 1 : i, b = r ? i + 1 : i;
    if (a != b) v[i] = (p[b] - p[a]) * (1.0 / (in.poses[idx[b]].t - in.poses[idx[a]].t));
  }
  // Observed bearings and their tangent bases (fixed).
  struct Obs {
    std::size_t frame;
    cv::Vec3d X, e1, e2;
  };
  std::vector<Obs> obs;
  for (std::size_t i = 0; i < n; ++i) {
    const auto& vw = in.views[idx[i]];
    for (std::size_t j = 0; j < vw.image_points.size(); ++j) {
      const cv::Vec3d b = bearing(in.cam, vw.image_points[j]);
      const cv::Vec3d h = std::abs(b[0]) < 0.9 ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
      cv::Vec3d e1 = h - b * b.dot(h);
      e1 *= 1.0 / cv::norm(e1);
      const cv::Vec3d e2 = b.cross(e1);
      obs.push_back({i, cv::Vec3d(vw.object_points[j].x, vw.object_points[j].y, vw.object_points[j].z), e1, e2});
    }
  }
  const double f = 0.5 * (in.cam.fx + in.cam.fy);
  double sigma_px = 1.0, fg = 1e-3, fa = 1e-2;  // starting scales, re-estimated every outer pass
  out.threads = opt.threads > 0 ? opt.threads : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
  for (int outer = 0; outer < opt.outer_iterations; ++outer) {
    // Pre-integration at the current shift and biases; gyro rates at the frame times.
    std::vector<Preint> pre(n);
    std::vector<cv::Vec3d> omega(n);
    for (std::size_t i = 0; i < n; ++i) {
      const double ti = in.poses[idx[i]].t + shift;
      omega[i] = sample_at(in.imu, ti).gyro - bg;
      if (i + 1 < n && link[i]) pre[i] = preintegrate(in.imu, ti, in.poses[idx[i + 1]].t + shift, bg, ba);
    }
    // Parameter blocks.
    std::vector<std::array<double, 3>> dR(n), P(n), V(n);
    for (std::size_t i = 0; i < n; ++i) {
      dR[i] = {0, 0, 0};
      P[i] = {p[i][0], p[i][1], p[i][2]};
      V[i] = {v[i][0], v[i][1], v[i][2]};
    }
    double dRci[3] = {0, 0, 0}, tci[3] = {t_ci[0], t_ci[1], t_ci[2]}, ds[1] = {0};
    double Bg[3] = {bg[0], bg[1], bg[2]}, Ba[3] = {ba[0], ba[1], ba[2]}, G[3] = {g[0], g[1], g[2]};
    ceres::Problem problem;
    double Rci0[9];
    flat(R_ci, Rci0);
    for (const auto& o : obs) {
      auto* c = new ReprojCost;
      for (int k = 0; k < 3; ++k) c->X[k] = o.X[k], c->e1[k] = o.e1[k], c->e2[k] = o.e2[k], c->omega[k] = omega[o.frame][k];
      c->f = f / sigma_px;  // whitened: residual / sigma
      flat(R[o.frame], c->Ri0);
      std::copy(Rci0, Rci0 + 9, c->Rci0);
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ReprojCost, 2, 3, 3, 3, 3, 3, 1>(c),
                               new ceres::HuberLoss(opt.huber_px / sigma_px), dR[o.frame].data(), P[o.frame].data(),
                               V[o.frame].data(), dRci, tci, ds);
    }
    std::size_t links = 0;
    for (std::size_t i = 0; i + 1 < n; ++i) {
      if (!pre[i].ok) continue;
      auto* c = new ImuCost;
      c->dt = pre[i].dt;
      flat(R[i], c->Ri0);
      flat(R[i + 1], c->Rj0);
      flat(pre[i].dR, c->dR);
      flat(pre[i].JRg, c->JRg);
      flat(pre[i].Jvg, c->Jvg);
      flat(pre[i].Jva, c->Jva);
      flat(pre[i].Jpg, c->Jpg);
      flat(pre[i].Jpa, c->Jpa);
      for (int k = 0; k < 3; ++k) c->dv[k] = pre[i].dv[k], c->dp[k] = pre[i].dp[k], c->bg0[k] = bg[k], c->ba0[k] = ba[k];
      if (!sqrt_information(pre[i].cov_g * (fg * fg) + pre[i].cov_a * (fa * fa), c->L)) {
        delete c;
        continue;
      }
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ImuCost, 9, 3, 3, 3, 3, 3, 3, 3, 3, 3>(c), nullptr,
                               dR[i].data(), P[i].data(), V[i].data(), dR[i + 1].data(), P[i + 1].data(), V[i + 1].data(),
                               Bg, Ba, G);
      ++links;
    }
    ceres::Solver::Options so;
    // Sparse backend: Eigen (the fetched build) or SuiteSparse (e.g. Ubuntu's apt build), else dense.
    if (ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::EIGEN_SPARSE)) {
      so.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
      so.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
    } else if (ceres::IsSparseLinearAlgebraLibraryTypeAvailable(ceres::SUITE_SPARSE)) {
      so.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
      so.sparse_linear_algebra_library_type = ceres::SUITE_SPARSE;
    } else {
      so.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;
    }
    so.max_num_iterations = opt.max_solver_iterations;
    so.num_threads = out.threads;
    so.logging_type = ceres::SILENT;
    ceres::Solver::Summary summary;
    ceres::Solve(so, &problem, &summary);
    out.solver_iterations += static_cast<int>(summary.iterations.size());
    if (!summary.IsSolutionUsable()) {
      out.message = "Ceres: " + summary.message;
      return out;
    }
    // Fold the perturbations in; move every state to the new exposure time (t + shift).
    const double step = ds[0];
    R_ci = R_ci * expm({dRci[0], dRci[1], dRci[2]});
    t_ci = {tci[0], tci[1], tci[2]};
    bg = {Bg[0], Bg[1], Bg[2]};
    ba = {Ba[0], Ba[1], Ba[2]};
    g = {G[0], G[1], G[2]};
    for (std::size_t i = 0; i < n; ++i) {
      const cv::Vec3d pi(P[i][0], P[i][1], P[i][2]), vi(V[i][0], V[i][1], V[i][2]);
      const cv::Matx33d Ri = R[i] * expm({dR[i][0], dR[i][1], dR[i][2]});
      R[i] = Ri * expm(omega[i] * step);
      p[i] = pi + vi * step;
      v[i] = vi;
    }
    shift += step;
    out.shift_steps_ms.push_back(std::abs(step) * 1e3);
    // Residual statistics at the solution; variance factors for the next pass.
    std::vector<double> rp;
    for (const auto& o : obs) {
      const cv::Vec3d Xc = R_ci * (R[o.frame].t() * (o.X - p[o.frame])) + t_ci;
      const cv::Vec3d b = Xc * (1.0 / cv::norm(Xc));
      rp.push_back(f * std::hypot(o.e1.dot(b), o.e2.dot(b)));
    }
    double ss = 0;
    for (double r : rp) ss += r * r;
    out.reprojection_rms_px = std::sqrt(ss / static_cast<double>(rp.size()));
    std::vector<double> sorted = rp;
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
    const double cap = 3.0 * sorted[sorted.size() / 2];
    double sc = 0;
    for (double r : rp) sc += std::min(r, cap) * std::min(r, cap);
    sigma_px = std::max(std::sqrt(sc / static_cast<double>(rp.size()) / 2.0), 1e-3);  // per axis
    double srot = 0, strans = 0;
    std::size_t nl = 0;
    for (std::size_t i = 0; i + 1 < n; ++i) {
      if (!pre[i].ok) continue;
      // Whitened residuals with the factors used in this pass, split into rotation / translation parts.
      const Preint Pq = preintegrate(in.imu, in.poses[idx[i]].t + shift, in.poses[idx[i + 1]].t + shift, bg, ba);
      if (!Pq.ok) continue;
      const cv::Vec3d rr = [&] {
        cv::Vec3d w;
        cv::Rodrigues(Pq.dR.t() * R[i].t() * R[i + 1], w);
        return w;
      }();
      const cv::Vec3d rv = R[i].t() * (v[i + 1] - v[i] - g * Pq.dt) - Pq.dv;
      const cv::Vec3d rpp = R[i].t() * (p[i + 1] - p[i] - v[i] * Pq.dt - 0.5 * g * Pq.dt * Pq.dt) - Pq.dp;
      double cr[3][3], ct[6][6];
      for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) cr[a][b] = Pq.cov_g(a, b);
      }
      for (int a = 0; a < 6; ++a) {
        for (int b = 0; b < 6; ++b) ct[a][b] = Pq.cov_a(3 + a, 3 + b);
      }
      cv::Mat Cr(3, 3, CV_64F, cr), Ct(6, 6, CV_64F, ct), Cri, Cti;
      if (cv::invert(Cr, Cri, cv::DECOMP_SVD) == 0 || cv::invert(Ct, Cti, cv::DECOMP_SVD) == 0) continue;
      cv::Mat r3 = (cv::Mat_<double>(3, 1) << rr[0], rr[1], rr[2]);
      cv::Mat r6 = (cv::Mat_<double>(6, 1) << rv[0], rv[1], rv[2], rpp[0], rpp[1], rpp[2]);
      srot += cv::Mat(r3.t() * Cri * r3).at<double>(0) / 3.0;    // ~ fg^2 when consistent
      strans += cv::Mat(r6.t() * Cti * r6).at<double>(0) / 6.0;  // ~ fa^2 (gyro part neglected)
      ++nl;
    }
    if (nl > 0) {
      const double fg_new = std::sqrt(srot / static_cast<double>(nl)), fa_new = std::sqrt(strans / static_cast<double>(nl));
      out.imu_whitened_rms = std::sqrt(0.5 * (srot / (fg * fg) + strans / (fa * fa)) / static_cast<double>(nl));
      if (std::isfinite(fg_new) && fg_new > 0) fg = fg_new;
      if (std::isfinite(fa_new) && fa_new > 0) fa = fa_new;
    }
    out.imu_links = links;
  }
  out.ok = true;
  out.R_ci = R_ci;
  out.t_ci = t_ci;
  out.shift_s = shift;
  out.gyro_bias = bg;
  out.accel_bias = ba;
  out.gravity_t = g;
  out.frames = n;
  out.corners = obs.size();
  out.sigma_px = sigma_px;
  out.gyro_factor = fg;
  out.accel_factor = fa;
  out.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  return out;
}

#endif

}  // namespace mscal::algorithms::camera_imu

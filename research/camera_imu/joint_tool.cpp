// Research only: one solve over several recordings with the camera's values free, which mscal's own refinement
// (vi_refine.cpp, whose pre-integration is used here) holds. docs/evidence/rig_recordings_20261224.md, joint solve.
//   joint_tool <spec.json>  -> result as JSON on stdout
// spec: {"groups": {name: {"camera": [fx,fy,cx,cy,k1,k2,p1,p2], "hold": ["focal","centre","distortion"], "prior": {"focal": [px, std]}}},
//        "boards": {name: {"start": [inward px, bend x, bend y], "hold": ["inward","bend"]}}, "size": 1.0, "hold_size": true,
//        "extrinsic": {"R_ci","t_ci"}, "hold_extrinsic": false, "threads": 3, "outer": 5,
//        "recordings": [{"name","dump","group","board","every","t_min","t_max","least_corners","tag_every","start": {"shift_s","gyro_bias","accel_bias","g"}, "hold_shift": false, "poses": {...}}],
//        "views": [{"dump","group","board","pick": [pose numbers]}]}
// Per corner the residual is in picture coordinates (px). Conventions as vi_refine: p_cam = R_ci p_imu + t_ci, t_imu = t_cam + shift.
#include "../../src/algorithms/src/camera_imu/vi_refine.cpp"

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <nlohmann/json.hpp>

using json = nlohmann::json;
using namespace mscal::algorithms::camera_imu;
using A3 = std::array<double, 3>;

namespace {
// vi_refine's pre-integration turns the mean acceleration of an interval by the attitude at its start, half a sample too early; here by the one in the middle.
Preint preint_mid(const std::vector<ImuSample>& imu, double t0, double t1, const cv::Vec3d& bg, const cv::Vec3d& ba) {
  Preint P;
  P.bg0 = bg, P.ba0 = ba;
  if (imu.empty() || t0 < imu.front().t || t1 > imu.back().t || t1 <= t0 || imu_gap(imu, t0, t1)) return P;
  std::vector<ImuSample> s{sample_at(imu, t0)};
  auto it = std::upper_bound(imu.begin(), imu.end(), t0, [](double v, const ImuSample& x) { return v < x.t; });
  for (; it != imu.end() && it->t < t1; ++it) s.push_back(*it);
  s.push_back(sample_at(imu, t1));
  const cv::Matx33d I = cv::Matx33d::eye();
  for (std::size_t k = 0; k + 1 < s.size(); ++k) {
    const double dt = s[k + 1].t - s[k].t;
    if (dt <= 0) continue;
    const cv::Vec3d w = 0.5 * (s[k].gyro + s[k + 1].gyro) - bg;
    const cv::Vec3d a = expm(w * (0.5 * dt)) * (0.5 * (s[k].accel + s[k + 1].accel) - ba);  // the middle acceleration, turned by the attitude in the middle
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

Preint preintegrate_as(bool mid, const std::vector<ImuSample>& i, double a, double b, const cv::Vec3d& g, const cv::Vec3d& c) { return mid ? preint_mid(i, a, b, g, c) : preintegrate(i, a, b, g, c); }
cv::Vec3d v3(const json& j) { return {j[0], j[1], j[2]}; }
cv::Matx33d m3(const json& j) { cv::Matx33d m; for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) m(r, c) = j[r][c]; return m; }
json jv(const cv::Vec3d& v) { return {v[0], v[1], v[2]}; }
json jm(const cv::Matx33d& m) { json j; for (int r = 0; r < 3; ++r) j.push_back({m(r, 0), m(r, 1), m(r, 2)}); return j; }

template <typename T> void project(const T* k, const T* x, T* u) {
  const T a = x[0] / x[2], b = x[1] / x[2], q = a * a + b * b, d = T(1) + k[4] * q + k[5] * q * q;
  u[0] = k[0] * (a * d + T(2) * k[6] * a * b + k[7] * (q + T(2) * a * a)) + k[2];
  u[1] = k[1] * (b * d + k[6] * (q + T(2) * b * b) + T(2) * k[7] * a * b) + k[3];
}

struct Corner { double X, Y, x, y, sx, sy, qx, qy; };  // on the board, in the picture, inward signs, place on the board in half widths

// Predicted corner minus found corner; R (board -> camera) and t given.
template <typename T> void corner(const Corner& c, const T* R, const T* t, const T* cam, const T* board, const T* size, double w, T* res) {
  const T z = board[1] * T(c.qx * c.qx) + board[2] * T(c.qy * c.qy);
  auto at = [&](double ax, double ay, T* u) {
    const T X[3] = {(T(c.X) + T(ax)) * size[0], (T(c.Y) + T(ay)) * size[0], z};
    T p[3]; mulv(R, X, p); for (int k = 0; k < 3; ++k) p[k] += t[k]; project(cam, p, u);
  };
  T u[2]; at(0, 0, u);
  if (c.sx != 0) {
    const double e = 1e-3; T a[2], b[2]; at(e, 0, a); at(0, e, b);
    for (int k = 0; k < 2; ++k) a[k] -= u[k], b[k] -= u[k];
    const T na = ceres::sqrt(a[0] * a[0] + a[1] * a[1]), nb = ceres::sqrt(b[0] * b[0] + b[1] * b[1]);
    for (int k = 0; k < 2; ++k) u[k] += board[0] * (T(c.sx) * a[k] / na + T(c.sy) * b[k] / nb);
  }
  res[0] = T(w) * (u[0] - T(c.x)); res[1] = T(w) * (u[1] - T(c.y));
}

struct FrameCost {  // one picture of a recording: the pose comes from the IMU's state
  std::vector<Corner> c; double w, omega[3], Ri0[9], Rci0[9];
  template <typename T> bool operator()(const T* dRi, const T* p, const T* v, const T* dRci, const T* tci, const T* ds, const T* cam, const T* board, const T* size, T* res) const {
    T E[9], Ri[9], Rr[9], R[9], r[3], Rci[9], RT[9], C[9], t[3], q[3];
    exp_r(dRi, E); mul(Ri0, E, Ri); for (int k = 0; k < 3; ++k) r[k] = T(omega[k]) * ds[0];
    exp_r(r, Rr); mul(Ri, Rr, R); exp_r(dRci, E); mul(Rci0, E, Rci);
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) RT[3 * a + b] = R[3 * b + a];
    mul(Rci, RT, C); for (int k = 0; k < 3; ++k) q[k] = -(p[k] + v[k] * ds[0]);
    mulv(C, q, t); for (int k = 0; k < 3; ++k) t[k] += tci[k];
    for (std::size_t i = 0; i < c.size(); ++i) corner(c[i], C, t, cam, board, size, w, res + 2 * i);
    return true;
  }
};
struct ViewCost {  // one picture without IMU
  std::vector<Corner> c; double w, R0[9];
  template <typename T> bool operator()(const T* dR, const T* t, const T* cam, const T* board, const T* size, T* res) const {
    T E[9], R[9]; exp_r(dR, E); mul(R0, E, R);
    for (std::size_t i = 0; i < c.size(); ++i) corner(c[i], R, t, cam, board, size, w, res + 2 * i);
    return true;
  }
};
struct BlockHuber : ceres::LossFunction {  // on the picture's rms per corner: a picture that does not fit counts less as a whole
  double a, n; BlockHuber(double a_, double n_) : a(a_), n(n_) {}
  void Evaluate(double s, double r[3]) const override { const double b = a * a * n; if (s <= b) { r[0] = s; r[1] = 1; r[2] = 0; } else { const double q = std::sqrt(s * b); r[0] = 2 * q - b; r[1] = std::max(1e-300, q / s); r[2] = -r[1] / (2 * s); } }
};
struct Step { double w; template <typename T> bool operator()(const T* a, const T* b, T* r) const { for (int k = 0; k < 3; ++k) r[k] = T(w) * (b[k] - a[k]); return true; } };
struct Prior { double v, w; template <typename T> bool operator()(const T* x, T* r) const { r[0] = T(w) * (T(0.5) * (x[0] + x[1]) - T(v)); return true; } };

struct Rec {
  std::string name, group, board; json spec; std::vector<ImuSample> imu; std::vector<double> t; std::vector<std::vector<Corner>> c;
  std::vector<cv::Matx33d> R; std::vector<cv::Vec3d> p, v; std::vector<char> link; std::vector<cv::Vec3d> bgs, bas; std::vector<int> seg; cv::Vec3d g; double shift = 0, sigma = 0.3, fg = 1e-3, fa = 1e-2; double imu_rms = 0; int links = 0;
  std::vector<A3> dR, P, V; std::vector<A3> Bg, Ba; A3 G; double ds[1]; std::vector<Preint> pre; std::vector<cv::Vec3d> om; std::vector<double> rms; std::vector<double> steps;
};
struct View { std::string group, board; std::vector<Corner> c; cv::Matx33d R; A3 dR, t; double rms = 0; };
struct Group { double cam[8]; json spec; double sigma = 0.3; };
struct Board { double b[3]; json spec; };

json load(const std::string& f) { std::ifstream i(f); if (!i) throw std::runtime_error("cannot read " + f); return json::parse(i); }
bool has(const json& s, const char* k, const char* v) { if (!s.contains(k)) return false; for (const auto& x : s[k]) if (x == v) return true; return false; }

std::vector<Corner> corners(const json& p, const cv::Vec4d& box, bool tags, int tag_every, int frame) {
  std::vector<Corner> o; const auto &ids = p["ids"], &X = p["X"], &x = p["px"];
  std::vector<int> seen; for (const auto& i : ids) { const int g = tags ? int(i) / 4 : int(i); if (seen.empty() || seen.back() != g) seen.push_back(g); }
  std::set<int> keep; const int e = int(seen.size()) >= 9 * tag_every || !tags ? tag_every : std::max(1, int(seen.size()) / 9);
  for (std::size_t k = 0; k < seen.size(); ++k) if ((int(k) + frame) % e == 0) keep.insert(seen[k]);
  static const double S[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
  for (std::size_t k = 0; k < ids.size(); ++k) {
    const int id = ids[k]; if (!keep.count(tags ? id / 4 : id)) continue;
    const double a = X[k][0], b = X[k][1];
    o.push_back({a, b, x[k][0], x[k][1], tags ? S[id % 4][0] : 0, tags ? S[id % 4][1] : 0, (a - box[0]) / box[2], (b - box[1]) / box[3]});
  }
  return o;
}
cv::Vec4d box(const json& d) {
  double a0 = 1e9, a1 = -1e9, b0 = 1e9, b1 = -1e9; for (const auto& p : d["poses"]) for (const auto& X : p["X"]) a0 = std::min(a0, double(X[0])), a1 = std::max(a1, double(X[0])), b0 = std::min(b0, double(X[1])), b1 = std::max(b1, double(X[1]));
  return {(a0 + a1) / 2, (b0 + b1) / 2, (a1 - a0) / 2, (b1 - b0) / 2};
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc < 2) { std::cerr << "usage: see the head of joint_tool.cpp\n"; return 2; }
  const auto t0 = std::chrono::steady_clock::now(); const json S = load(argv[1]); std::map<std::string, Group> G; std::map<std::string, Board> BD; std::vector<Rec> Q; std::vector<View> W;
  for (const auto& [n, s] : S["groups"].items()) { auto& g = G[n]; g.spec = s; for (int k = 0; k < 8; ++k) g.cam[k] = s["camera"][k]; }
  for (const auto& [n, s] : S["boards"].items()) { auto& b = BD[n]; b.spec = s; for (int k = 0; k < 3; ++k) b.b[k] = s.contains("start") ? double(s["start"][k]) : 0; }
  cv::Matx33d Rci = m3(S["extrinsic"]["R_ci"]); cv::Vec3d tci = v3(S["extrinsic"]["t_ci"]); double size[1] = {S.value("size", 1.0)};
  for (const auto& s : S.value("recordings", json::array())) {
    const json d = load(s["dump"]); Rec r; r.spec = s; r.name = s["name"]; r.group = s["group"]; r.board = s["board"]; G.at(r.group); BD.at(r.board);
    for (const auto& m : d["imu"]) r.imu.push_back({m[0], {m[1], m[2], m[3]}, {m[4], m[5], m[6]}});
    const auto bx = box(d); const auto& st = s["start"]; const cv::Vec3d bg0 = v3(st["gyro_bias"]), ba0 = v3(st["accel_bias"]); r.g = v3(st["g"]); r.shift = st["shift_s"]; if (S.contains("fix_fg")) r.fg = S["fix_fg"]; if (S.contains("fix_fa")) r.fa = S["fix_fa"];
    const int every = s.value("every", 3), te = s.value("tag_every", 1), least = s.value("least_corners", 0); const double a = s.value("t_min", -1e300), b = s.value("t_max", 1e300), dt = d["frame_dt"]; double last = -1e300; int n = 0;
    const json out = s.value("outside", json());  // [t0, t1]: a stretch left out
    for (const auto& p : d["poses"]) {
      const double t = p["t"]; if (t < a || t > b || t - last < (every - 0.5) * dt || int(p["ids"].size()) < least) continue;
      if (!out.is_null() && t >= double(out[0]) && t < double(out[1])) continue;
      if (t + r.shift < r.imu.front().t + 0.1 || t + r.shift > r.imu.back().t - 0.1) continue;
      auto c = corners(p, bx, true, te, n++); if (c.size() < 8) continue;
      const cv::Matx33d Rtc = m3(p["R_ct"]).t(); r.t.push_back(t); last = t; r.c.push_back(c); r.R.push_back(Rtc * Rci); r.p.push_back(v3(p["p_tc"]) + Rtc * tci);
    }
    const std::size_t N = r.t.size(); if (N < 20) throw std::runtime_error(r.name + ": under 20 pictures"); r.v.assign(N, {0, 0, 0}); r.link.assign(N, 0); const double wander = S.value("wander_s", 0.0); r.seg.assign(N, 0); if (wander > 0) for (std::size_t i = 0; i < N; ++i) r.seg[i] = int((r.t[i] - r.t[0]) / wander); r.bgs.assign(r.seg.back() + 1, bg0); r.bas.assign(r.seg.back() + 1, ba0);
    for (std::size_t i = 0; i + 1 < N; ++i) r.link[i] = r.t[i + 1] - r.t[i] <= S.value("max_gap", 1.0);
    for (std::size_t i = 0; i < N; ++i) { const std::size_t x = i > 0 && r.link[i - 1] ? i - 1 : i, y = i + 1 < N && r.link[i] ? i + 1 : i; if (x != y) r.v[i] = (r.p[y] - r.p[x]) * (1 / (r.t[y] - r.t[x])); }
    Q.push_back(std::move(r));
  }
  for (const auto& s : S.value("views", json::array())) {
    const json d = load(s["dump"]); const auto bx = box(d); const bool tags = s.value("tags", true); int n = 0; std::set<int> pick; if (s.contains("pick")) for (const auto& i : s["pick"]) pick.insert(int(i));
    for (const auto& p : d["poses"]) { const int i = n++; if (!pick.empty() && !pick.count(i)) continue; View v; v.group = s["group"]; v.board = s["board"]; G.at(v.group); BD.at(v.board); v.c = corners(p, bx, tags, 1, 0); v.R = m3(p["R_ct"]); const cv::Vec3d t = -(v.R * v3(p["p_tc"])); v.t = {t[0], t[1], t[2]}; W.push_back(std::move(v)); }
  }
  const bool mid_attitude = !S.value("start_attitude", false); const double huber = S.value("huber", 2.0); json shared; int outer = S.value("outer", 5); double cost = 0; int its = 0; bool conv = false;
  for (int o = 0; o < outer; ++o) {
    ceres::Problem P; double dRci[3] = {0, 0, 0}, T[3] = {tci[0], tci[1], tci[2]}, R0[9]; flat(Rci, R0); P.AddParameterBlock(dRci, 3); P.AddParameterBlock(T, 3); P.AddParameterBlock(size, 1);
    for (auto& [n, g] : G) {
      P.AddParameterBlock(g.cam, 8); std::vector<int> h; if (has(g.spec, "hold", "focal")) h.insert(h.end(), {0, 1}); if (has(g.spec, "hold", "centre")) h.insert(h.end(), {2, 3}); if (has(g.spec, "hold", "distortion")) h.insert(h.end(), {4, 5, 6, 7});
      if (h.size() == 8) P.SetParameterBlockConstant(g.cam); else if (!h.empty()) P.SetManifold(g.cam, new ceres::SubsetManifold(8, h));
      if (g.spec.contains("prior") && g.spec["prior"].contains("focal")) P.AddResidualBlock(new ceres::AutoDiffCostFunction<Prior, 1, 8>(new Prior{g.spec["prior"]["focal"][0], 1 / double(g.spec["prior"]["focal"][1])}), nullptr, g.cam);
    }
    for (auto& [n, b] : BD) { P.AddParameterBlock(b.b, 3); const bool i = has(b.spec, "hold", "inward"), z = has(b.spec, "hold", "bend"); if (i && z) P.SetParameterBlockConstant(b.b); else if (i || z) P.SetManifold(b.b, new ceres::SubsetManifold(3, i ? std::vector<int>{0} : std::vector<int>{1, 2})); }
    if (S.value("hold_extrinsic", false)) P.SetParameterBlockConstant(dRci), P.SetParameterBlockConstant(T);
    if (S.value("hold_size", true)) P.SetParameterBlockConstant(size);
    std::vector<ceres::ResidualBlockId> ids;
    for (auto& r : Q) {
      const std::size_t n = r.t.size(); r.dR.assign(n, {0, 0, 0}); r.P.resize(n); r.V.resize(n); r.pre.assign(n, {}); r.om.resize(n); r.links = 0; r.ds[0] = 0;
      for (int k = 0; k < 3; ++k) r.G[k] = r.g[k]; r.Bg.resize(r.bgs.size()); r.Ba.resize(r.bas.size()); for (std::size_t j = 0; j < r.bgs.size(); ++j) for (int k = 0; k < 3; ++k) r.Bg[j][k] = r.bgs[j][k], r.Ba[j][k] = r.bas[j][k];
      for (std::size_t j = 0; j + 1 < r.bgs.size(); ++j) { const double y = S.value("wander_gyro", 5e-4), a = S.value("wander_accel", 0.01); P.AddResidualBlock(new ceres::AutoDiffCostFunction<Step, 3, 3, 3>(new Step{1 / y}), nullptr, r.Bg[j].data(), r.Bg[j + 1].data()); P.AddResidualBlock(new ceres::AutoDiffCostFunction<Step, 3, 3, 3>(new Step{1 / a}), nullptr, r.Ba[j].data(), r.Ba[j + 1].data()); }
      P.AddParameterBlock(r.ds, 1); if (r.spec.value("hold_shift", false)) P.SetParameterBlockConstant(r.ds);
      for (std::size_t i = 0; i < n; ++i) {
        for (int k = 0; k < 3; ++k) r.P[i][k] = r.p[i][k], r.V[i][k] = r.v[i][k];
        const double ti = r.t[i] + r.shift; r.om[i] = sample_at(r.imu, ti).gyro - r.bgs[r.seg[i]]; if (i + 1 < n && r.link[i]) r.pre[i] = preintegrate_as(mid_attitude, r.imu, ti, r.t[i + 1] + r.shift, r.bgs[r.seg[i]], r.bas[r.seg[i]]);
      }
      for (std::size_t i = 0; i < n; ++i) {
        auto* f = new FrameCost; f->c = r.c[i]; f->w = 1 / r.sigma; for (int k = 0; k < 3; ++k) f->omega[k] = r.om[i][k]; flat(r.R[i], f->Ri0); std::copy(R0, R0 + 9, f->Rci0);
        P.AddResidualBlock(new ceres::AutoDiffCostFunction<FrameCost, ceres::DYNAMIC, 3, 3, 3, 3, 3, 1, 8, 3, 1>(f, int(2 * r.c[i].size())), new BlockHuber(huber, 2.0 * r.c[i].size()), r.dR[i].data(), r.P[i].data(), r.V[i].data(), dRci, T, r.ds, G[r.group].cam, BD[r.board].b, size);
        if (i + 1 < n && r.pre[i].ok) {
          auto c = std::make_unique<ImuCost>(); const auto& q = r.pre[i]; c->dt = q.dt; flat(r.R[i], c->Ri0); flat(r.R[i + 1], c->Rj0); flat(q.dR, c->dR); flat(q.JRg, c->JRg); flat(q.Jvg, c->Jvg); flat(q.Jva, c->Jva); flat(q.Jpg, c->Jpg); flat(q.Jpa, c->Jpa);
          for (int k = 0; k < 3; ++k) c->dv[k] = q.dv[k], c->dp[k] = q.dp[k], c->bg0[k] = r.bgs[r.seg[i]][k], c->ba0[k] = r.bas[r.seg[i]][k];
          if (!sqrt_information(q.cov_g * (r.fg * r.fg) + q.cov_a * (r.fa * r.fa), c->L)) continue;
          P.AddResidualBlock(new ceres::AutoDiffCostFunction<ImuCost, 9, 3, 3, 3, 3, 3, 3, 3, 3, 3>(c.release()), new BlockHuber(3.0, 9), r.dR[i].data(), r.P[i].data(), r.V[i].data(), r.dR[i + 1].data(), r.P[i + 1].data(), r.V[i + 1].data(), r.Bg[r.seg[i]].data(), r.Ba[r.seg[i]].data(), r.G.data()); ++r.links;
        }
      }
    }
    for (auto& v : W) { auto* f = new ViewCost; f->c = v.c; f->w = 1 / G[v.group].sigma; flat(v.R, f->R0); v.dR = {0, 0, 0}; P.AddResidualBlock(new ceres::AutoDiffCostFunction<ViewCost, ceres::DYNAMIC, 3, 3, 8, 3, 1>(f, int(2 * v.c.size())), new BlockHuber(huber, 2.0 * v.c.size()), v.dR.data(), v.t.data(), G[v.group].cam, BD[v.board].b, size); }
    ceres::Solver::Options so; so.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY; so.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE; so.max_num_iterations = S.value("iterations", 30); so.num_threads = S.value("threads", 3); so.logging_type = ceres::SILENT; so.jacobi_scaling = true; so.function_tolerance = 1e-8;
    ceres::Solver::Summary sum; ceres::Solve(so, &P, &sum); if (!sum.IsSolutionUsable()) throw std::runtime_error("Ceres: " + sum.message); its += int(sum.iterations.size()); cost = sum.final_cost;
    // Formal uncertainty of the shared values and of each shift in the last round: the pictures' own unknowns taken out.
    if (o + 1 == outer && S.value("covariance", true)) {
      std::vector<double*> sh; std::vector<std::string> nm; auto add = [&](double* b, const std::string& n) { if (!P.IsParameterBlockConstant(b)) sh.push_back(b), nm.push_back(n); };
      add(dRci, "rotation"); add(T, "t_ci"); add(size, "size"); for (auto& [n, g] : G) add(g.cam, "camera " + n); for (auto& [n, b] : BD) add(b.b, "board " + n); for (auto& r : Q) add(r.ds, "shift " + r.name);
      const std::set<double*> is(sh.begin(), sh.end()); std::vector<double*> all, blocks; P.GetParameterBlocks(&all); for (double* b : all) if (!P.IsParameterBlockConstant(b) && !is.count(b)) blocks.push_back(b); blocks.insert(blocks.end(), sh.begin(), sh.end());
      ceres::Problem::EvaluateOptions eo; eo.parameter_blocks = blocks; eo.num_threads = so.num_threads; ceres::CRSMatrix J; P.Evaluate(eo, nullptr, nullptr, nullptr, &J);
      Eigen::Map<Eigen::SparseMatrix<double, Eigen::RowMajor>> M(J.num_rows, J.num_cols, long(J.values.size()), J.rows.data(), J.cols.data(), J.values.data()); Eigen::SparseMatrix<double> H = Eigen::SparseMatrix<double>(M.transpose()) * Eigen::SparseMatrix<double>(M); for (int i = 0; i < H.cols(); ++i) H.coeffRef(i, i) += 1e-9;
      int m = 0; for (double* b : sh) m += P.ParameterBlockTangentSize(b); Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> L(H); Eigen::MatrixXd E = Eigen::MatrixXd::Zero(H.cols(), m); for (int i = 0; i < m; ++i) E(H.cols() - m + i, i) = 1; const Eigen::MatrixXd C = L.solve(E).bottomRows(m);
      int at = 0; for (std::size_t i = 0; i < sh.size(); ++i) { json a; const int k = P.ParameterBlockTangentSize(sh[i]); for (int q = 0; q < k; ++q) a.push_back(std::sqrt(std::max(0.0, C(at + q, at + q)))); shared["std"][nm[i]] = a; at += k; }
    }
    Rci = Rci * expm({dRci[0], dRci[1], dRci[2]}); tci = {T[0], T[1], T[2]}; double big = 0;
    for (auto& r : Q) {
      const std::size_t n = r.t.size(); const double st = r.ds[0]; for (std::size_t j = 0; j < r.bgs.size(); ++j) r.bgs[j] = {r.Bg[j][0], r.Bg[j][1], r.Bg[j][2]}, r.bas[j] = {r.Ba[j][0], r.Ba[j][1], r.Ba[j][2]}; r.g = {r.G[0], r.G[1], r.G[2]}; r.shift += st; r.steps.push_back(1e3 * st); big = std::max(big, std::abs(st));
      for (std::size_t i = 0; i < n; ++i) { const cv::Matx33d a = r.R[i] * expm({r.dR[i][0], r.dR[i][1], r.dR[i][2]}); r.R[i] = a * expm(r.om[i] * st); r.v[i] = {r.V[i][0], r.V[i][1], r.V[i][2]}; r.p[i] = cv::Vec3d(r.P[i][0], r.P[i][1], r.P[i][2]) + r.v[i] * st; }
      r.rms.assign(n, 0); double Rc[9], t[3]; std::vector<double> per;
      for (std::size_t i = 0; i < n; ++i) { const cv::Matx33d C = Rci * r.R[i].t(); const cv::Vec3d q = tci - C * r.p[i]; flat(C, Rc); for (int k = 0; k < 3; ++k) t[k] = q[k]; double s = 0, e[2]; for (const auto& c : r.c[i]) { corner(c, Rc, t, G[r.group].cam, BD[r.board].b, size, 1.0, e); s += e[0] * e[0] + e[1] * e[1]; } r.rms[i] = std::sqrt(s / (2.0 * r.c[i].size())); }
      per = r.rms; std::nth_element(per.begin(), per.begin() + long(n / 2), per.end()); r.sigma = std::max(per[n / 2], 1e-3);
      std::vector<double> a, b; r.imu_rms = 0; double ss = 0; int m = 0;
      for (std::size_t i = 0; i + 1 < n; ++i) {
        if (!r.pre[i].ok) continue; const Preint q = preintegrate_as(mid_attitude, r.imu, r.t[i] + r.shift, r.t[i + 1] + r.shift, r.bgs[r.seg[i]], r.bas[r.seg[i]]); if (!q.ok) continue; cv::Vec3d rr; cv::Rodrigues(q.dR.t() * r.R[i].t() * r.R[i + 1], rr);
        const cv::Vec3d rv = r.R[i].t() * (r.v[i + 1] - r.v[i] - r.g * q.dt) - q.dv, rp = r.R[i].t() * (r.p[i + 1] - r.p[i] - r.v[i] * q.dt - 0.5 * r.g * q.dt * q.dt) - q.dp; Eigen::Matrix3d Cr; Eigen::Matrix<double, 6, 6> Ct; Eigen::Vector3d x(rr[0], rr[1], rr[2]); Eigen::Matrix<double, 6, 1> y; y << rv[0], rv[1], rv[2], rp[0], rp[1], rp[2];
        for (int g = 0; g < 3; ++g) for (int h = 0; h < 3; ++h) Cr(g, h) = q.cov_g(g, h); for (int g = 0; g < 6; ++g) for (int h = 0; h < 6; ++h) Ct(g, h) = q.cov_a(3 + g, 3 + h);
        a.push_back(x.dot(Cr.ldlt().solve(x)) / 3); b.push_back(y.dot(Ct.ldlt().solve(y)) / 6); ++m;
      }
      auto mid = [](std::vector<double> v) { std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end()); return v[v.size() / 2]; };
      if (m > 10) { const double g = std::sqrt(mid(a) / 0.789), h = std::sqrt(mid(b) / 0.891); for (std::size_t i = 0; i < a.size(); ++i) ss += (3 * std::min(a[i] / (r.fg * r.fg), 9.0) + 6 * std::min(b[i] / (r.fa * r.fa), 9.0)) / 9; r.imu_rms = std::sqrt(ss / m); if (g > 0) r.fg = g; if (h > 0) r.fa = h; if (S.contains("fix_fg")) r.fg = S["fix_fg"]; if (S.contains("fix_fa")) r.fa = S["fix_fa"]; }  // median of chi2(3)/3 and chi2(6)/6
    }
    for (auto& [n, g] : G) { std::vector<double> per; for (auto& v : W) if (v.group == n) { v.R = v.R * expm({v.dR[0], v.dR[1], v.dR[2]}); double Rc[9], s = 0, e[2]; flat(v.R, Rc); for (const auto& c : v.c) { corner(c, Rc, v.t.data(), g.cam, BD[v.board].b, size, 1.0, e); s += e[0] * e[0] + e[1] * e[1]; } v.rms = std::sqrt(s / (2.0 * v.c.size())); per.push_back(v.rms); } if (!per.empty()) { std::nth_element(per.begin(), per.begin() + long(per.size() / 2), per.end()); g.sigma = std::max(per[per.size() / 2], 1e-3); } }
    conv = big < 2e-6;
  }
  json out = shared; out["R_ci"] = jm(Rci); out["t_ci"] = jv(tci); out["size"] = size[0]; out["cost"] = cost; out["iterations"] = its; out["shift_settled"] = conv; out["seconds"] = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  for (auto& [n, g] : G) out["cameras"][n] = {{"camera", std::vector<double>(g.cam, g.cam + 8)}, {"views_rms_px", g.sigma}};
  for (auto& [n, b] : BD) out["boards"][n] = std::vector<double>(b.b, b.b + 3);
  for (auto& r : Q) { double s = 0; for (double x : r.rms) s += x * x; out["recordings"][r.name] = {{"shift_s", r.shift}, {"gyro_bias", jv(r.bgs[0])}, {"accel_bias", jv(r.bas[0])}, {"accel_wander", [&] { cv::Vec3d lo(1e9, 1e9, 1e9), hi(-1e9, -1e9, -1e9); for (const auto& b : r.bas) for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], b[k]), hi[k] = std::max(hi[k], b[k]); return jv(hi - lo); }()}, {"g", jv(r.g)}, {"gravity", cv::norm(r.g)}, {"pictures", r.t.size()}, {"links", r.links}, {"rms_px", std::sqrt(s / double(r.rms.size()))}, {"middle_px", r.sigma}, {"gyro_factor", r.fg}, {"accel_factor", r.fa}, {"imu_whitened", r.imu_rms}, {"shift_steps_ms", r.steps}}; }
  std::cout << out.dump() << "\n"; return 0;
} catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 1; }

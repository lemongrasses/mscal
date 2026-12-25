// Trial only: scans of a room made of rectangles from a moving spinning LiDAR, every point at its own time, in the ASL layout that
// mscal reads (mav0/lidar0/data.csv, data/<ns>.xyzit). Used by recording.py. No library needed: g++ -O3 -std=c++20 scans.cpp -o scans
//   scans <poses.bin> <rects.bin> <out folder> <rings> <columns> <fov deg> <scans> <first stamp s> <shift s> <noise m> <offset m> <scale> <seed> [sweep s] [from scan to scan s]
// poses.bin: rows of t, R (row by row), p: the LiDAR in the world on an even grid, true time. rects.bin: rows of centre, R (columns: the two
// directions in the plane, the normal), the two half sizes. True time = stamp + shift. Measured distance = distance x scale + offset + noise.
// A sweep takes 0.1 s, and so does the way from scan to scan. With a sweep of 0 every point is taken at the stamp itself (a control: nothing to
// straighten).
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using V = std::array<double, 3>;
using M = std::array<double, 9>;
static V operator-(const V& a, const V& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
static double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static V col(const M& R, int c) { return {R[c], R[3 + c], R[6 + c]}; }
static V tmul(const M& R, const V& v) { return {dot(col(R, 0), v), dot(col(R, 1), v), dot(col(R, 2), v)}; }  // R^T v
static M mul(const M& a, const M& b) {
  M c{};
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) for (int k = 0; k < 3; ++k) c[3 * i + j] += a[3 * i + k] * b[3 * k + j];
  return c;
}
static M expm(const V& w) {
  const double a = std::sqrt(dot(w, w)), s = a < 1e-9 ? 1 : std::sin(a) / a, c = a < 1e-9 ? .5 : (1 - std::cos(a)) / (a * a);
  const double x = w[0], y = w[1], z = w[2];
  return {1 - c * (y * y + z * z), c * x * y - s * z, c * x * z + s * y, c * x * y + s * z, 1 - c * (x * x + z * z), c * y * z - s * x, c * x * z - s * y, c * y * z + s * x, 1 - c * (x * x + y * y)};
}
static V logm(const M& R) {  // small turns only
  return {.5 * (R[7] - R[5]), .5 * (R[2] - R[6]), .5 * (R[3] - R[1])};
}
static std::vector<double> load(const char* p) {
  std::ifstream f(p, std::ios::binary | std::ios::ate);
  std::vector<double> v(static_cast<std::size_t>(f.tellg()) / 8);
  f.seekg(0), f.read(reinterpret_cast<char*>(v.data()), static_cast<std::streamsize>(v.size() * 8));
  return v;
}

int main(int argc, char** argv) {
  if (argc < 14 || argc > 16) return std::fprintf(stderr, "usage: see the head of scans.cpp\n"), 2;
  const auto P = load(argv[1]), Q = load(argv[2]);
  const std::filesystem::path out = std::filesystem::path(argv[3]) / "mav0" / "lidar0";
  const int rings = std::atoi(argv[4]), columns = std::atoi(argv[5]), scans = std::atoi(argv[7]);
  const double fov = std::atof(argv[6]), first = std::atof(argv[8]), shift = std::atof(argv[9]), noise = std::atof(argv[10]), offset = std::atof(argv[11]), scale = std::atof(argv[12]), sweep = argc > 14 ? std::atof(argv[14]) : .1, period = argc > 15 ? std::atof(argv[15]) : .1;
  const std::size_t n = P.size() / 13, m = Q.size() / 14;
  const double t0 = P[0], dt = P[13] - P[0], pi = std::acos(-1.0);
  std::vector<M> R(n);
  std::vector<V> p(n), w(n, V{0, 0, 0});
  for (std::size_t i = 0; i < n; ++i) {
    for (int k = 0; k < 9; ++k) R[i][k] = P[13 * i + 1 + k];
    for (int k = 0; k < 3; ++k) p[i][k] = P[13 * i + 10 + k];
  }
  for (std::size_t i = 0; i + 1 < n; ++i) {
    M D{};
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) D[3 * a + b] = dot(col(R[i], a), col(R[i + 1], b));
    w[i] = logm(D);
  }
  const auto pose = [&](double t, M* Rt, V* pt) {
    const double x = (t - t0) / dt;
    const std::size_t i = static_cast<std::size_t>(x);
    if (x < 0 || i + 1 >= n) std::fprintf(stderr, "time %f outside of the path\n", t), std::exit(1);
    const double u = x - static_cast<double>(i);
    *Rt = mul(R[i], expm({u * w[i][0], u * w[i][1], u * w[i][2]}));
    for (int k = 0; k < 3; ++k) (*pt)[k] = p[i][k] + u * (p[i + 1][k] - p[i][k]);
  };
  struct Rect { V c, u, v, n; double hu, hv; };
  std::vector<Rect> rect(m);
  for (std::size_t i = 0; i < m; ++i) {
    M A;
    for (int k = 0; k < 9; ++k) A[k] = Q[14 * i + 3 + k];
    rect[i] = {{Q[14 * i], Q[14 * i + 1], Q[14 * i + 2]}, col(A, 0), col(A, 1), col(A, 2), Q[14 * i + 12], Q[14 * i + 13]};
  }
  std::filesystem::create_directories(out / "data");
  std::ofstream csv(out / "data.csv");
  csv << "#timestamp [ns],filename\n";
  std::mt19937_64 rng(static_cast<std::uint64_t>(std::atoll(argv[13])));
  std::normal_distribution<double> n01(0, 1);
  constexpr int kBlock = 16;
  std::vector<std::array<float, 5>> rec;
  for (int k = 0; k < scans; ++k) {
    const double stamp = first + period * k;
    rec.clear();
    for (int c0 = 0; c0 < columns; c0 += kBlock) {
      M Rt; V pt;
      pose(stamp + shift + sweep * (c0 + .5 * kBlock) / columns, &Rt, &pt);
      const double a0 = 2 * pi * c0 / columns - .05, a1 = 2 * pi * (c0 + kBlock) / columns + .05;
      const V side0{-std::sin(a0), std::cos(a0), 0}, side1{std::sin(a1), -std::cos(a1), 0};
      std::vector<const Rect*> seen;
      for (const auto& r : rect) {  // is any corner on the inner side of both edges of this wedge
        bool in0 = false, in1 = false;
        for (int q = 0; q < 4; ++q) {
          V X;
          for (int a = 0; a < 3; ++a) X[a] = r.c[a] + (q & 1 ? r.hu : -r.hu) * r.u[a] + (q & 2 ? r.hv : -r.hv) * r.v[a] - pt[a];
          X = tmul(Rt, X);
          in0 |= dot(side0, X) > 0, in1 |= dot(side1, X) > 0;
        }
        if (in0 && in1) seen.push_back(&r);
      }
      for (int c = c0; c < c0 + kBlock && c < columns; ++c) {
        const double tau = sweep * c / columns, az = 2 * pi * c / columns;
        pose(stamp + shift + tau, &Rt, &pt);
        std::vector<double> best(static_cast<std::size_t>(rings), 1e9);
        for (const Rect* r : seen) {
          const V o = pt - r->c, nl = tmul(Rt, r->n), ul = tmul(Rt, r->u), vl = tmul(Rt, r->v);
          const double on = dot(o, r->n), ou = dot(o, r->u), ov = dot(o, r->v);
          for (int b = 0; b < rings; ++b) {
            const double el = fov * (.5 - static_cast<double>(b) / (rings - 1)) * pi / 180;
            const V d{std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
            const double l = -on / dot(d, nl);
            if (l > 0 && l < best[b] && std::abs(ou + l * dot(d, ul)) <= r->hu && std::abs(ov + l * dot(d, vl)) <= r->hv) best[b] = l;
          }
        }
        for (int b = 0; b < rings; ++b) {
          if (best[b] > 1e8) continue;
          const double el = fov * (.5 - static_cast<double>(b) / (rings - 1)) * pi / 180, l = best[b] * scale + offset + noise * n01(rng);
          rec.push_back({static_cast<float>(l * std::cos(el) * std::cos(az)), static_cast<float>(l * std::cos(el) * std::sin(az)), static_cast<float>(l * std::sin(el)), 0.f, static_cast<float>(tau)});
        }
      }
    }
    const std::string name = std::to_string(1600000000000000000LL + std::llround(stamp * 1e9));
    std::ofstream(out / "data" / (name + ".xyzit"), std::ios::binary).write(reinterpret_cast<const char*>(rec.data()), static_cast<std::streamsize>(rec.size() * sizeof(rec[0])));
    csv << name << "," << name << ".xyzit\n";
  }
}

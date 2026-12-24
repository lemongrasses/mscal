// Allan variance: MATLAB golden parity (port fidelity) and synthetic known-answer tests
// (independent of MATLAB, so a shared mistake in both would still be caught).

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>
#include <sstream>

#include "imu_noise/allan.hpp"
#include "tree_path.hpp"

namespace mscal::algorithms::imu_noise {
namespace {

const std::string kFixtures = mscal::testing::tree_path(MSCAL_FIXTURES_DIR);

std::vector<std::vector<double>> read_csv(const std::string& path, std::vector<std::string>* header) {
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  std::stringstream hs(line);
  for (std::string h; std::getline(hs, h, ',');) header->push_back(h);
  std::vector<std::vector<double>> rows;
  while (std::getline(in, line)) {
    std::stringstream ss(line);
    std::vector<double> row;
    for (std::string c; std::getline(ss, c, ',');) row.push_back(c == "NaN" || c.empty() ? std::nan("") : std::stod(c));
    rows.push_back(row);
  }
  return rows;
}

int col(const std::vector<std::string>& h, const std::string& name) {
  for (std::size_t i = 0; i < h.size(); ++i) {
    if (h[i] == name) return static_cast<int>(i);
  }
  return -1;
}

TEST(Allan, MatchesMatlabGoldenFixture) {
  std::vector<std::string> ih, gh;
  const auto input = read_csv(kFixtures + "/imu_allan/matlab_reference_input.csv", &ih);
  const auto golden = read_csv(kFixtures + "/imu_allan/matlab_reference_allan_curve.csv", &gh);
  ASSERT_EQ(input.size(), 8192u);
  ASSERT_EQ(golden.size(), 82u);
  const double t0 = (input.back()[0] - input.front()[0]) / static_cast<double>(input.size() - 1);
  const auto ms = cluster_sizes(input.size(), 100);
  ASSERT_EQ(ms.size(), golden.size());
  const char* axes[6] = {"gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z"};
  for (int a = 0; a < 6; ++a) {
    std::vector<double> data;
    for (const auto& r : input) data.push_back(r[static_cast<std::size_t>(a + 1)]);
    const auto curve = allan_deviation(std::move(data), t0, ms);
    const int ac = col(gh, std::string(axes[a]) + "_adev");
    for (std::size_t i = 0; i < ms.size(); ++i) {
      EXPECT_EQ(ms[i], static_cast<std::size_t>(golden[i][1])) << "row " << i;
      const double g = golden[i][static_cast<std::size_t>(ac)];
      if (std::isnan(g)) {
        EXPECT_TRUE(std::isnan(curve.adev[i]));
      } else {
        EXPECT_NEAR(curve.adev[i], g, 1e-9 * std::max(1.0, std::abs(g))) << axes[a] << " row " << i;
      }
    }
    const auto fit = fit_noise(curve, 100, FitLimits{});
    const auto& g0 = golden.front();
    for (const auto& [name, value] : {std::pair<std::string, double>{"_N", fit.n}, {"_K", fit.k}, {"_B", fit.b}, {"_tauB", fit.tau_b_s}}) {
      const double expect = g0[static_cast<std::size_t>(col(gh, axes[a] + name))];
      EXPECT_NEAR(value, expect, 1e-6 * std::abs(expect)) << axes[a] << name;
    }
  }
}

TEST(Allan, ClusterSizesEndAtPowerOfTwo) {
  const auto ms = cluster_sizes(8192, 100);
  EXPECT_EQ(ms.front(), 1u);
  EXPECT_EQ(ms.back(), 4096u);
  for (std::size_t i = 1; i < ms.size(); ++i) EXPECT_GT(ms[i], ms[i - 1]);
}

// White noise with density N: per-sample sigma = N / sqrt(dt).
TEST(Allan, RecoversWhiteNoiseDensity) {
  const double dt = 0.005, N = 8e-5;  // TUM-VI-like gyro
  std::mt19937_64 rng(1);
  std::normal_distribution<double> g(0.0, N / std::sqrt(dt));
  std::vector<double> x(400000);
  for (auto& v : x) v = g(rng);
  const auto curve = allan_deviation(std::move(x), dt, cluster_sizes(400000, 100));
  const auto fit = fit_noise(curve, 100, FitLimits{});
  ASSERT_TRUE(fit.n_ok);
  EXPECT_NEAR(fit.n, N, 0.05 * N);
}

// Bias random walk with density K: bias increments ~ N(0, K^2 dt). Allan: sigma = K sqrt(tau/3).
// This pins the definition of K (rad/s^1.5) independently of ErrorModel.m.
TEST(Allan, RecoversRateRandomWalkDensity) {
  const double dt = 0.01, K = 2e-5;
  const std::size_t n = 4000000;  // 40000 s
  std::mt19937_64 rng(2);
  std::normal_distribution<double> step(0.0, K * std::sqrt(dt));
  std::vector<double> x(n);
  double bias = 0;
  for (auto& v : x) {
    bias += step(rng);
    v = bias;
  }
  const auto curve = allan_deviation(std::move(x), dt, cluster_sizes(n, 100));
  FitLimits lim;
  lim.rrw_tau_min_s = 10;
  const auto fit = fit_noise(curve, 100, lim);
  ASSERT_TRUE(fit.k_ok);
  EXPECT_NEAR(fit.k, K, 0.25 * K);  // single realisation: Allan estimates at long tau are noisy
}

TEST(Allan, UnitConversionsFromFirstPrinciples) {
  const double rad2deg = 180.0 / M_PI;
  // 1/sqrt(s) = sqrt(3600)/sqrt(h) = 60/sqrt(h)
  EXPECT_DOUBLE_EQ(gyro_n_to_deg_per_sqrt_h(1.0), rad2deg * 60.0);
  // rad/s/sqrt(s) -> deg/h/sqrt(h): x rad2deg x 3600 (per s -> per h) x 60 (1/sqrt(s) -> 1/sqrt(h))
  EXPECT_DOUBLE_EQ(gyro_k_to_deg_per_h_per_sqrt_h(1.0), rad2deg * 216000.0);
  EXPECT_DOUBLE_EQ(gyro_b_to_deg_per_h(1.0), rad2deg * 3600.0);
  EXPECT_DOUBLE_EQ(accel_n_to_m_per_s_per_sqrt_h(1.0), 60.0);
  EXPECT_DOUBLE_EQ(accel_k_to_m_per_s2_per_sqrt_h(1.0), 60.0);
  EXPECT_NEAR(accel_b_to_micro_g(9.80665e-6), 1.0, 1e-12);
  // ErrorModel.m's K/60 is not one of these; it would be 216000*60 = 1.296e7 times smaller.
  EXPECT_GT(gyro_k_to_deg_per_h_per_sqrt_h(1.0) / (rad2deg / 60.0), 1e7);
}

}  // namespace
}  // namespace mscal::algorithms::imu_noise

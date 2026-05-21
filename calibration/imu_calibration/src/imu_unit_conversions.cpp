#include "mscal/calibration/imu_calibration/imu_unit_conversions.hpp"

#include <cmath>

namespace mscal::calibration::imu_calibration {
namespace {

constexpr double kRad2Deg = 180.0 / M_PI;

}  // namespace

double gyro_noise_density_to_deg_per_sqrt_hour(double n) {
  return kRad2Deg * n * 60.0;
}

double gyro_rate_random_walk_to_deg_per_sqrt_hour(double k) {
  return kRad2Deg * k / 60.0;
}

double gyro_bias_instability_to_deg_per_hour(double b) {
  return kRad2Deg * b * 3600.0;
}

double accel_noise_density_to_m_per_s_per_sqrt_hour(double n) {
  return n * 60.0;
}

double accel_rate_random_walk_to_m_per_s2_per_sqrt_hour(double k) {
  return k / 60.0;
}

double accel_bias_instability_to_mgal(double b) {
  return b * 100000.0;
}

void map_gyro_axis_fit(ImuNoiseAxisFit& out,
                       const backend::allan_variance::AllanAxisNoise& n) {
  out.noise_density     = n.random_walk;
  out.random_walk       = n.rate_random_walk;
  out.bias_instability  = n.bias_instability;
  out.bias_instability_tau_s = n.bias_instability_tau_s;
  out.random_walk_fit_index      = n.random_walk_fit_index;
  out.rate_random_walk_fit_index = n.rate_random_walk_fit_index;
  out.bias_fit_index             = n.bias_fit_index;
  out.random_walk_ok             = n.random_walk_ok();
  out.rate_random_walk_ok        = n.rate_random_walk_ok();
  out.bias_instability_ok        = n.bias_ok();
  out.noise_density_converted =
      gyro_noise_density_to_deg_per_sqrt_hour(out.noise_density);
  out.random_walk_converted =
      gyro_rate_random_walk_to_deg_per_sqrt_hour(out.random_walk);
  out.bias_instability_converted =
      gyro_bias_instability_to_deg_per_hour(out.bias_instability);
}

void map_accel_axis_fit(ImuNoiseAxisFit& out,
                        const backend::allan_variance::AllanAxisNoise& n) {
  out.noise_density     = n.random_walk;
  out.random_walk       = n.rate_random_walk;
  out.bias_instability  = n.bias_instability;
  out.bias_instability_tau_s = n.bias_instability_tau_s;
  out.random_walk_fit_index      = n.random_walk_fit_index;
  out.rate_random_walk_fit_index = n.rate_random_walk_fit_index;
  out.bias_fit_index             = n.bias_fit_index;
  out.random_walk_ok             = n.random_walk_ok();
  out.rate_random_walk_ok        = n.rate_random_walk_ok();
  out.bias_instability_ok        = n.bias_ok();
  out.noise_density_converted =
      accel_noise_density_to_m_per_s_per_sqrt_hour(out.noise_density);
  out.random_walk_converted =
      accel_rate_random_walk_to_m_per_s2_per_sqrt_hour(out.random_walk);
  out.bias_instability_converted =
      accel_bias_instability_to_mgal(out.bias_instability);
}

}  // namespace mscal::calibration::imu_calibration

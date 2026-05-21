// imu_unit_conversions.hpp — ErrorModel.m table conversions for Allan noise.

#pragma once

#include "mscal/backend/allan_variance/allan_result.hpp"
#include "mscal/calibration/result.hpp"

namespace mscal::calibration::imu_calibration {

// Populate ImuNoiseAxisFit from a backend AllanAxisNoise record.
void map_gyro_axis_fit(ImuNoiseAxisFit& out,
                       const backend::allan_variance::AllanAxisNoise& n);

void map_accel_axis_fit(ImuNoiseAxisFit& out,
                        const backend::allan_variance::AllanAxisNoise& n);

// Gyro conversions (ErrorModel.m).
double gyro_noise_density_to_deg_per_sqrt_hour(double n_rad_per_s_per_sqrt_hz);
double gyro_rate_random_walk_to_deg_per_sqrt_hour(double k_rad_per_s_sqrt_hz);
double gyro_bias_instability_to_deg_per_hour(double b_rad_per_s);

// Accel conversions (ErrorModel.m).
double accel_noise_density_to_m_per_s_per_sqrt_hour(
    double n_m_per_s2_per_sqrt_hz);
double accel_rate_random_walk_to_m_per_s2_per_sqrt_hour(
    double k_m_per_s2_sqrt_hz);
double accel_bias_instability_to_mgal(double b_m_per_s2);

}  // namespace mscal::calibration::imu_calibration

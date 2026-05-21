#include "mscal/calibration/imu_calibration/imu_calibration_runner.hpp"

#include "mscal/backend/allan_variance/imu_allan.hpp"
#include "mscal/calibration/imu_calibration/imu_quality.hpp"
#include "mscal/calibration/imu_calibration/imu_unit_conversions.hpp"
#include "mscal/calibration/imu_calibration/imu_artifact_writers.hpp"

namespace mscal::calibration::imu_calibration {

Expected<ImuCalibrationOutput> run_imu_calibration(
    const ImuDataset& dataset,
    const ImuDiagnostics& diagnostics,
    const ImuCalibrationOptions& options) {
  backend::allan_variance::AllanOptions allan_opt;
  allan_opt.max_num_m = options.allan_max_num_m;

  auto allan =
      backend::allan_variance::compute_imu_allan_matlab_compatible(dataset,
                                                                 allan_opt);
  if (!allan.ok()) {
    return allan.error();
  }

  ImuCalibrationOutput out;
  out.allan = allan.value();

  auto& r = out.result;
  r.schema            = "mscal.imu_noise.v1";
  r.run_id            = options.run_id;
  r.sensor_id         = dataset.sensor_id;
  r.input_path        = options.input_path.empty() ? diagnostics.input_path
                                                   : options.input_path;
  r.sample_count      = diagnostics.sample_count;
  r.sample_rate_hz    = out.allan.sample_rate_hz;
  r.duration_s        = diagnostics.duration_s;
  r.allan_method      = "matlab_compatible_overlapping";
  r.allan_integrated_signal = true;
  r.allan_mean_dt_t0        = true;
  r.allan_max_num_m         = options.allan_max_num_m;

  map_gyro_axis_fit(r.gyro_x, out.allan.gyro_x_noise);
  map_gyro_axis_fit(r.gyro_y, out.allan.gyro_y_noise);
  map_gyro_axis_fit(r.gyro_z, out.allan.gyro_z_noise);
  map_accel_axis_fit(r.accel_x, out.allan.accel_x_noise);
  map_accel_axis_fit(r.accel_y, out.allan.accel_y_noise);
  map_accel_axis_fit(r.accel_z, out.allan.accel_z_noise);

  r.warnings = out.allan.warnings;

  out.quality =
      evaluate_imu_calibration_quality(diagnostics, out.allan, options.profile);

  out.diagnostics.schema   = "mscal.diagnostics.v1";
  out.diagnostics.run_id   = options.run_id;
  out.diagnostics.has_imu  = true;
  out.diagnostics.imu      = diagnostics;

  return out;
}

Status write_imu_calibration_artifacts(const std::string& out_dir,
                                       const ImuCalibrationOutput& output) {
  return write_imu_calibration_artifacts_impl(out_dir, output);
}

}  // namespace mscal::calibration::imu_calibration

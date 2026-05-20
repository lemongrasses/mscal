// CalibrationRequest / CalibrationResult variants, BackendContext,
// CapabilityRegistry.

#include "check_macros.hpp"

#include "mscal/calibration/backend_context.hpp"
#include "mscal/calibration/capability_registry.hpp"
#include "mscal/calibration/request.hpp"
#include "mscal/calibration/result.hpp"
#include "mscal/capabilities.hpp"

#include <string>
#include <variant>

using namespace mscal;

int main() {
  // CapabilityRegistry: enable/has/list/disable.
  CapabilityRegistry reg;
  MSCAL_CHECK(reg.empty());
  reg.enable(std::string{capability::kAprilGridDetector});
  reg.enable("ceres");
  MSCAL_CHECK(reg.has("aprilgrid_detector"));
  MSCAL_CHECK(reg.has("ceres"));
  MSCAL_CHECK(!reg.has("nonexistent"));
  MSCAL_CHECK_EQ(reg.size(), static_cast<std::size_t>(2));
  MSCAL_CHECK_EQ(reg.list().size(), static_cast<std::size_t>(2));
  reg.disable("ceres");
  MSCAL_CHECK(!reg.has("ceres"));

  // from_build mirrors the macros in mscal/capabilities.hpp.
  CapabilityRegistry built = CapabilityRegistry::from_build();
  MSCAL_CHECK_EQ(built.has("aprilgrid_detector"), MSCAL_WITH_APRILGRID != 0);
  MSCAL_CHECK_EQ(built.has("gui"),                MSCAL_WITH_GUI != 0);
  MSCAL_CHECK_EQ(built.has("ceres"),              MSCAL_WITH_CERES != 0);

  // BackendContext.
  BackendContext ctx;
  ctx.capabilities = &built;
  ctx.workspace_dir = "/tmp/mscal_workspace";
  ctx.rng_seed = 42;
  ctx.run_id = "abcdef";
  MSCAL_CHECK_EQ(ctx.has_capability("aprilgrid_detector"),
                 MSCAL_WITH_APRILGRID != 0);
  MSCAL_CHECK(!ctx.has_capability("ros2"));

  // ImuNoiseRequest defaults.
  ImuNoiseRequest req;
  MSCAL_CHECK(req.schema == std::string{"mscal.calibration_request.v1"});
  MSCAL_CHECK(req.calibration_type == std::string{"imu_noise"});
  MSCAL_CHECK(req.mode == std::string{"offline"});
  MSCAL_CHECK_EQ(req.sensor_id.kind(), SensorKind::Imu);
  MSCAL_CHECK_EQ(req.sensor_id.id(), std::string{"imu0"});
  MSCAL_CHECK_NEAR(req.allan.min_tau_s, 0.01,  1e-12);
  MSCAL_CHECK_NEAR(req.allan.max_tau_s, 1000.0, 1e-9);
  MSCAL_CHECK(req.allan.use_overlapping);

  // CameraIntrinsicsRequest with a target.
  CameraIntrinsicsRequest cam_req;
  cam_req.image_dir = "/tmp/img";
  cam_req.model = CameraModel::PinholeRadTan;
  cam_req.target = CheckerboardConfig{7, 10, 0.04};
  MSCAL_CHECK_EQ(target_type_of(cam_req.target), TargetType::Checkerboard);
  MSCAL_CHECK(std::string{camera_model_name(cam_req.model)}
              == std::string{"pinhole_radtan"});

  // CalibrationRequest variant holds either.
  CalibrationRequest any{req};
  MSCAL_CHECK(std::holds_alternative<ImuNoiseRequest>(any));
  any = cam_req;
  MSCAL_CHECK(std::holds_alternative<CameraIntrinsicsRequest>(any));

  // ImuNoiseResult / CameraIntrinsicsResult basics.
  ImuNoiseResult inr;
  inr.sensor_id = SensorId{SensorKind::Imu, "imu0"};
  inr.sample_rate_hz = 200.0;
  inr.gyro_x.noise_density = 1e-4;
  MSCAL_CHECK_NEAR(inr.gyro_x.noise_density, 1e-4, 1e-12);

  CameraIntrinsicsResult cir;
  cir.model = CameraModel::PinholeRadTan;
  cir.fx = 612.0; cir.fy = 612.0; cir.cx = 320.0; cir.cy = 240.0;
  cir.distortion_type = "radtan";
  cir.distortion_coefficients = {-0.1, 0.05, 0.0, 0.0, 0.0};
  cir.reprojection_rmse_px = 0.25;
  MSCAL_CHECK_EQ(cir.distortion_coefficients.size(), static_cast<std::size_t>(5));

  // CalibrationResult variant.
  CalibrationResult cres{inr};
  MSCAL_CHECK(std::holds_alternative<ImuNoiseResult>(cres));
  cres = cir;
  MSCAL_CHECK(std::holds_alternative<CameraIntrinsicsResult>(cres));

  MSCAL_TEST_REPORT("calibration");
}

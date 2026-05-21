// Unit tests for M4a camera intrinsics solver skeleton.
// fake_intrinsics_solver exists only in this translation unit.

#include "check_macros.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_result.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_solver_registry.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"

using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TargetObservation;
using mscal::TargetType;
using mscal::Vec2;
using mscal::Vec3;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationResult;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsSolverRegistry;
using mscal::calibration::camera_intrinsics::ICameraIntrinsicsSolver;
using mscal::calibration::camera_intrinsics::validate_camera_intrinsics_request;

namespace {

TargetObservation make_checkerboard_observation(int rows, int cols,
                                                double square_m) {
  TargetObservation obs;
  obs.camera_id   = SensorId{SensorKind::Camera, "cam0"};
  obs.target_type = TargetType::Checkerboard;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int id = r * cols + c;
      obs.target_point_ids.push_back(id);
      obs.image_points_px.emplace_back(100.0 + c * 10.0, 200.0 + r * 10.0);
      obs.object_points_target.emplace_back(
          static_cast<double>(c) * square_m,
          static_cast<double>(r) * square_m,
          0.0);
    }
  }
  obs.quality.accepted_point_count = static_cast<int>(obs.point_count());
  obs.quality.is_full_grid         = true;
  return obs;
}

CameraIntrinsicsCalibrationRequest make_valid_request() {
  CameraIntrinsicsCalibrationRequest req;
  req.sensor_id    = SensorId{SensorKind::Camera, "cam0"};
  req.target_type  = "checkerboard";
  req.image_width  = 640;
  req.image_height = 480;
  req.observations.push_back(make_checkerboard_observation(7, 10, 0.04));
  req.observations.push_back(make_checkerboard_observation(7, 10, 0.04));
  return req;
}

class FakeIntrinsicsSolver : public ICameraIntrinsicsSolver {
 public:
  std::string_view solver_name() const override { return "fake_intrinsics_solver"; }

  bool supports_camera_model(std::string_view camera_model) const override {
    return camera_model == "pinhole";
  }

  ::mscal::Expected<CameraIntrinsicsCalibrationResult> solve(
      const CameraIntrinsicsCalibrationRequest& request) override {
    if (auto v = validate_camera_intrinsics_request(request); !v.ok()) {
      return v;
    }

    CameraIntrinsicsCalibrationResult out;
    out.sensor_id    = request.sensor_id;
    out.solver_name  = std::string{solver_name()};
    out.camera_model = "pinhole";
    out.image_width  = request.image_width;
    out.image_height = request.image_height;
    out.fx           = 500.0;
    out.fy           = 501.0;
    out.cx           = static_cast<double>(request.image_width) / 2.0;
    out.cy           = static_cast<double>(request.image_height) / 2.0;
    out.distortion_coefficients = {0.0, 0.0, 0.0, 0.0, 0.0};
    out.rms_reprojection_error  = 0.25;
    out.success                 = true;

    for (const auto& obs : request.observations) {
      if (!obs.empty()) {
        ++out.view_count;
        out.observation_count += obs.point_count();
      }
    }
    return out;
  }
};

void register_fake_solver(CameraIntrinsicsSolverRegistry& registry) {
  registry.register_solver(CameraIntrinsicsSolverRegistry::Entry{
      "fake_intrinsics_solver",
      []() { return std::make_unique<FakeIntrinsicsSolver>(); },
      [](std::string_view model) { return model == "pinhole"; },
      "test-only fake intrinsics solver (not linked in production CLI)"});
}

}  // namespace

int main() {
  {
    CameraIntrinsicsSolverRegistry reg;
    MSCAL_CHECK(reg.supported_solvers().empty());
    MSCAL_CHECK(!reg.has_solver("fake_intrinsics_solver"));
  }

  {
    CameraIntrinsicsSolverRegistry reg;
    register_fake_solver(reg);
    auto r = reg.resolve_solver("opencv_intrinsics");
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("opencv_intrinsics") != std::string::npos);
  }

  {
    CameraIntrinsicsSolverRegistry reg;
    register_fake_solver(reg);
    MSCAL_CHECK(reg.has_solver("fake_intrinsics_solver"));

    register_fake_solver(reg);
    MSCAL_CHECK(reg.has_solver("fake_intrinsics_solver"));

    auto solver = reg.resolve_solver("fake_intrinsics_solver");
    MSCAL_CHECK(solver.ok());
    MSCAL_CHECK(solver.value()->solver_name() ==
                std::string_view{"fake_intrinsics_solver"});
  }

  {
    CameraIntrinsicsSolverRegistry reg;
    register_fake_solver(reg);
    auto solver = reg.resolve_for_camera_model("pinhole");
    MSCAL_CHECK(solver.ok());
    MSCAL_CHECK(solver.value()->supports_camera_model("pinhole"));
    MSCAL_CHECK(!solver.value()->supports_camera_model("fisheye"));
  }

  {
    auto req = make_valid_request();
    MSCAL_CHECK(validate_camera_intrinsics_request(req).ok());

    CameraIntrinsicsSolverRegistry reg;
    register_fake_solver(reg);
    auto solver = reg.resolve_solver("fake_intrinsics_solver");
    MSCAL_CHECK(solver.ok());
    auto solved = solver.value()->solve(req);
    MSCAL_CHECK(solved.ok());
    const auto& out = solved.value();
    MSCAL_CHECK(out.success);
    MSCAL_CHECK(out.sensor_id.id() == std::string{"cam0"});
    MSCAL_CHECK(out.solver_name == std::string{"fake_intrinsics_solver"});
    MSCAL_CHECK_EQ(out.image_width, 640);
    MSCAL_CHECK_EQ(out.image_height, 480);
    MSCAL_CHECK_EQ(out.view_count, static_cast<std::size_t>(2));
    MSCAL_CHECK_EQ(out.observation_count, static_cast<std::size_t>(140));
    MSCAL_CHECK(std::abs(out.fx - 500.0) < 1e-9);
    MSCAL_CHECK(std::abs(out.fy - 501.0) < 1e-9);
    MSCAL_CHECK(std::abs(out.cx - 320.0) < 1e-9);
    MSCAL_CHECK(std::abs(out.cy - 240.0) < 1e-9);
    MSCAL_CHECK_EQ(out.distortion_coefficients.size(), static_cast<std::size_t>(5));
    MSCAL_CHECK(std::abs(out.rms_reprojection_error - 0.25) < 1e-9);
  }

  {
    auto req = make_valid_request();
    req.observations.clear();
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    MSCAL_CHECK_EQ(validate_camera_intrinsics_request(req).code(),
                   ErrorCode::InvalidArgument);
  }

  {
    auto req = make_valid_request();
    req.image_width = 0;
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    req = make_valid_request();
    req.image_height = -1;
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
  }

  {
    auto req = make_valid_request();
    req.observations[0].image_points_px[0].x() = std::numeric_limits<double>::quiet_NaN();
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    MSCAL_CHECK(validate_camera_intrinsics_request(req).message().find("non-finite") !=
                std::string::npos);
  }

  {
    auto req = make_valid_request();
    req.observations[0].object_points_target[0].z() =
        std::numeric_limits<double>::infinity();
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
  }

  {
    auto req = make_valid_request();
    req.observations[0].target_point_ids[0] = 0;
    req.observations[0].target_point_ids[1] = 0;
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    MSCAL_CHECK(validate_camera_intrinsics_request(req).message().find("duplicate") !=
                std::string::npos);
  }

  {
    auto req = make_valid_request();
    req.observations[0] = TargetObservation{};
    req.observations[0].image_points_px = {Vec2{0, 0}, Vec2{1, 1}, Vec2{2, 2}};
    req.observations[0].object_points_target = {Vec3{}, Vec3{}, Vec3{}};
    req.observations[0].target_point_ids     = {0, 1, 2};
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    MSCAL_CHECK(validate_camera_intrinsics_request(req).message().find("fewer than") !=
                std::string::npos);
  }

  MSCAL_TEST_REPORT("camera_intrinsics_solver_common");
}

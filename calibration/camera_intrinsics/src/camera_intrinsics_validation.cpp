#include "mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp"

#include <cmath>
#include <unordered_set>

#include "mscal/core/error_codes.hpp"

namespace mscal::calibration::camera_intrinsics {
namespace {

constexpr std::size_t kMinPointsPerView = 4;

bool is_finite(double v) {
  return std::isfinite(v);
}

}  // namespace

Status validate_camera_intrinsics_request(
    const CameraIntrinsicsCalibrationRequest& request) {
  using ErrorCode = mscal::ErrorCode;

  if (request.sensor_id.kind() != SensorKind::Camera) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires a camera sensor_id");
  }
  if (request.sensor_id.id().empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires a non-empty sensor id");
  }
  if (request.target_type.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires target_type");
  }
  if (request.image_width <= 0 || request.image_height <= 0) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires image_width and "
                        "image_height > 0");
  }
  if (request.observations.empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires at least one observation");
  }

  std::size_t successful_views = 0;
  for (std::size_t view = 0; view < request.observations.size(); ++view) {
    const auto& obs = request.observations[view];
    if (obs.empty()) continue;

    if (obs.point_count() < kMinPointsPerView) {
      return Status::fail(
          ErrorCode::InvalidArgument,
          "observation " + std::to_string(view) +
              " has fewer than " + std::to_string(kMinPointsPerView) + " point pairs");
    }

    if (!obs.is_consistent()) {
      return Status::fail(ErrorCode::InvalidArgument,
                          "observation " + std::to_string(view) +
                              " has inconsistent parallel vectors");
    }

    std::unordered_set<int> corner_ids;
    for (std::size_t i = 0; i < obs.point_count(); ++i) {
      const auto& ip = obs.image_points_px[i];
      const auto& op = obs.object_points_target[i];
      if (!is_finite(ip.x()) || !is_finite(ip.y()) || !is_finite(op.x()) ||
          !is_finite(op.y()) || !is_finite(op.z())) {
        return Status::fail(ErrorCode::InvalidArgument,
                            "observation " + std::to_string(view) +
                                " contains non-finite point coordinates");
      }
      const int id = i < obs.target_point_ids.size()
                         ? obs.target_point_ids[i]
                         : static_cast<int>(i);
      if (!corner_ids.insert(id).second) {
        return Status::fail(ErrorCode::InvalidArgument,
                            "observation " + std::to_string(view) +
                                " contains duplicate corner id " +
                                std::to_string(id));
      }
    }
    ++successful_views;
  }

  if (successful_views == 0) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "camera intrinsics request requires at least one "
                        "non-empty observation view");
  }

  return Status{};
}

}  // namespace mscal::calibration::camera_intrinsics

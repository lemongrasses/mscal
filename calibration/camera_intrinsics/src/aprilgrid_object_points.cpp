#include "mscal/calibration/camera_intrinsics/aprilgrid_object_points.hpp"

#include <string>
#include <unordered_set>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::calibration::camera_intrinsics {

using ::mscal::ErrorCode;
using ::mscal::Expected;
using ::mscal::Status;
using ::mscal::Vec3;

Status validate_aprilgrid_geometry(const AprilGridObjectGeometry& geom) {
  if (geom.tag_rows <= 0 || geom.tag_cols <= 0) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "aprilgrid tag_rows and tag_cols must each be > 0");
  }
  if (geom.tag_size_m <= 0.0) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "aprilgrid tag_size_m must be > 0");
  }
  if (geom.tag_spacing < 0.0) {
    return Status::fail(ErrorCode::TargetConfigInvalid,
                        "aprilgrid tag_spacing must be >= 0");
  }
  return {};
}

Expected<Vec3> aprilgrid_object_point(const AprilGridObjectGeometry& geom,
                                      int global_corner_id) {
  if (auto st = validate_aprilgrid_geometry(geom); !st.ok()) {
    return st;
  }
  if (global_corner_id < 0 || global_corner_id >= geom.corner_count()) {
    return Status::fail(ErrorCode::InvalidArgument,
                        "aprilgrid global corner id out of range: " +
                            std::to_string(global_corner_id));
  }

  const int tag_id   = global_corner_id / 4;
  const int corner_k = global_corner_id % 4;
  const int tag_row  = tag_id / geom.tag_cols;
  const int tag_col  = tag_id % geom.tag_cols;

  const double size  = geom.tag_size_m;
  const double pitch = size * (1.0 + geom.tag_spacing);
  const double x0    = tag_col * pitch;
  const double y0    = tag_row * pitch;

  switch (corner_k) {
    case 0:  return Vec3{x0, y0, 0.0};                 // top-left
    case 1:  return Vec3{x0 + size, y0, 0.0};          // top-right
    case 2:  return Vec3{x0 + size, y0 + size, 0.0};   // bottom-right
    case 3:  return Vec3{x0, y0 + size, 0.0};          // bottom-left
    default: break;
  }
  return Status::fail(ErrorCode::InvalidArgument,
                      "aprilgrid corner_k out of range");
}

Expected<std::vector<Vec3>> build_aprilgrid_object_points(
    const AprilGridObjectGeometry& geom,
    const std::vector<int>& global_corner_ids) {
  if (auto st = validate_aprilgrid_geometry(geom); !st.ok()) {
    return st;
  }
  std::vector<Vec3> points;
  points.reserve(global_corner_ids.size());
  std::unordered_set<int> seen;
  for (const int id : global_corner_ids) {
    if (!seen.insert(id).second) {
      return Status::fail(ErrorCode::InvalidArgument,
                          "duplicate aprilgrid corner id " + std::to_string(id));
    }
    auto pt = aprilgrid_object_point(geom, id);
    if (!pt.ok()) {
      return pt.error();
    }
    points.push_back(pt.value());
  }
  return points;
}

}  // namespace mscal::calibration::camera_intrinsics

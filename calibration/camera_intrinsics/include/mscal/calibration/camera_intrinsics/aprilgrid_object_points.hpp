// aprilgrid_object_points — derive 3D target-frame corner coordinates for an
// AprilGrid from global corner ids (M5as).
//
// Corner id convention (matches docs/aprilgrid_detector_design.md):
//   global_corner_id = tag_id * 4 + corner_k
//   tag_id           = tag_row * tag_cols + tag_col   (row-major)
//   corner_k in 0..3 : 0=top-left, 1=top-right, 2=bottom-right, 3=bottom-left
//
// Coordinate convention (target plane, z = 0):
//   x increases across tag columns, y increases across tag rows.
//   physical gap = tag_spacing * tag_size_m
//   tag pitch    = tag_size_m * (1 + tag_spacing)
//
// No third-party dependency beyond mscal_core geometry types.

#pragma once

#include <vector>

#include "mscal/core/expected.hpp"
#include "mscal/geometry/vec.hpp"

namespace mscal::calibration::camera_intrinsics {

// Geometry needed to place AprilGrid corners; a thin projection of
// mscal::AprilGridConfig so this header stays free of the core variant.
struct AprilGridObjectGeometry {
  int    tag_rows{0};
  int    tag_cols{0};
  double tag_size_m{0.0};
  double tag_spacing{0.0};  // unitless ratio: gap = tag_spacing * tag_size_m

  // Total number of corners on the full grid (tag_rows * tag_cols * 4).
  int corner_count() const noexcept { return tag_rows * tag_cols * 4; }
};

// Validates geometry only (tag_rows>0, tag_cols>0, tag_size_m>0, tag_spacing>=0).
::mscal::Status validate_aprilgrid_geometry(const AprilGridObjectGeometry& geom);

// Returns the target-frame 3D coordinate for one global corner id, or an error
// if the geometry or id is invalid.
::mscal::Expected<::mscal::Vec3> aprilgrid_object_point(
    const AprilGridObjectGeometry& geom, int global_corner_id);

// Builds object points for a set of global corner ids in the given order.
// Rejects invalid geometry, out-of-range ids, and duplicate ids.
::mscal::Expected<std::vector<::mscal::Vec3>> build_aprilgrid_object_points(
    const AprilGridObjectGeometry& geom, const std::vector<int>& global_corner_ids);

}  // namespace mscal::calibration::camera_intrinsics

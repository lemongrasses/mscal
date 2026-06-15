// Unit tests for M5as AprilGrid object point builder.

#include "check_macros.hpp"

#include <cmath>
#include <vector>

#include "mscal/calibration/camera_intrinsics/aprilgrid_object_points.hpp"
#include "mscal/core/error_codes.hpp"

using mscal::ErrorCode;
using mscal::Vec3;
using mscal::calibration::camera_intrinsics::AprilGridObjectGeometry;
using mscal::calibration::camera_intrinsics::aprilgrid_object_point;
using mscal::calibration::camera_intrinsics::build_aprilgrid_object_points;
using mscal::calibration::camera_intrinsics::validate_aprilgrid_geometry;

namespace {

bool approx(const Vec3& v, double x, double y, double z) {
  return std::abs(v.x() - x) < 1e-9 && std::abs(v.y() - y) < 1e-9 &&
         std::abs(v.z() - z) < 1e-9;
}

}  // namespace

int main() {
  // 4x4 grid; tag_size 0.1, tag_spacing 0.2 -> pitch 0.12.
  AprilGridObjectGeometry geom;
  geom.tag_rows    = 4;
  geom.tag_cols    = 4;
  geom.tag_size_m  = 0.1;
  geom.tag_spacing = 0.2;

  MSCAL_CHECK(validate_aprilgrid_geometry(geom).ok());
  MSCAL_CHECK_EQ(geom.corner_count(), 64);

  // tag 0 (row 0, col 0): origin at (0,0).
  {
    auto k0 = aprilgrid_object_point(geom, 0);
    auto k1 = aprilgrid_object_point(geom, 1);
    auto k2 = aprilgrid_object_point(geom, 2);
    auto k3 = aprilgrid_object_point(geom, 3);
    MSCAL_CHECK(k0.ok() && k1.ok() && k2.ok() && k3.ok());
    MSCAL_CHECK(approx(k0.value(), 0.0, 0.0, 0.0));        // top-left
    MSCAL_CHECK(approx(k1.value(), 0.1, 0.0, 0.0));        // top-right
    MSCAL_CHECK(approx(k2.value(), 0.1, 0.1, 0.0));        // bottom-right
    MSCAL_CHECK(approx(k3.value(), 0.0, 0.1, 0.0));        // bottom-left
  }

  // tag 1 (row 0, col 1): x0 = pitch = 0.12.
  {
    auto k0 = aprilgrid_object_point(geom, 4);   // tag_id 1, corner 0
    auto k1 = aprilgrid_object_point(geom, 5);
    MSCAL_CHECK(k0.ok() && k1.ok());
    MSCAL_CHECK(approx(k0.value(), 0.12, 0.0, 0.0));
    MSCAL_CHECK(approx(k1.value(), 0.22, 0.0, 0.0));
  }

  // first tag of second row (row 1, col 0): tag_id 4, y0 = pitch = 0.12.
  {
    auto k0 = aprilgrid_object_point(geom, 16);  // tag_id 4, corner 0
    MSCAL_CHECK(k0.ok());
    MSCAL_CHECK(approx(k0.value(), 0.0, 0.12, 0.0));
  }

  // last tag (row 3, col 3): tag_id 15, origin (0.36, 0.36).
  {
    auto k0 = aprilgrid_object_point(geom, 60);  // tag_id 15, corner 0
    auto k2 = aprilgrid_object_point(geom, 62);
    MSCAL_CHECK(k0.ok() && k2.ok());
    MSCAL_CHECK(approx(k0.value(), 0.36, 0.36, 0.0));
    MSCAL_CHECK(approx(k2.value(), 0.46, 0.46, 0.0));
  }

  // Invalid global corner ids.
  {
    MSCAL_CHECK_EQ(aprilgrid_object_point(geom, -1).error().code(),
                   ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(aprilgrid_object_point(geom, 64).error().code(),
                   ErrorCode::InvalidArgument);
    MSCAL_CHECK_EQ(aprilgrid_object_point(geom, 1000).error().code(),
                   ErrorCode::InvalidArgument);
  }

  // Invalid geometry.
  {
    AprilGridObjectGeometry bad = geom;
    bad.tag_rows = 0;
    MSCAL_CHECK_EQ(validate_aprilgrid_geometry(bad).code(),
                   ErrorCode::TargetConfigInvalid);
    bad = geom;
    bad.tag_size_m = 0.0;
    MSCAL_CHECK_EQ(validate_aprilgrid_geometry(bad).code(),
                   ErrorCode::TargetConfigInvalid);
    bad = geom;
    bad.tag_spacing = -0.1;
    MSCAL_CHECK_EQ(validate_aprilgrid_geometry(bad).code(),
                   ErrorCode::TargetConfigInvalid);
  }

  // tag_spacing == 0 is valid (tags abut with no gap).
  {
    AprilGridObjectGeometry tight = geom;
    tight.tag_spacing = 0.0;
    auto k0 = aprilgrid_object_point(tight, 4);  // tag_id 1, col 1, pitch=size
    MSCAL_CHECK(k0.ok());
    MSCAL_CHECK(approx(k0.value(), 0.1, 0.0, 0.0));
  }

  // Builder: partial, ordered set of ids is allowed.
  {
    std::vector<int> ids = {62, 0, 16};
    auto pts = build_aprilgrid_object_points(geom, ids);
    MSCAL_CHECK(pts.ok());
    MSCAL_CHECK_EQ(pts.value().size(), static_cast<std::size_t>(3));
    MSCAL_CHECK(approx(pts.value()[0], 0.46, 0.46, 0.0));
    MSCAL_CHECK(approx(pts.value()[1], 0.0, 0.0, 0.0));
    MSCAL_CHECK(approx(pts.value()[2], 0.0, 0.12, 0.0));
  }

  // Builder: duplicate id rejects.
  {
    std::vector<int> ids = {0, 1, 0};
    auto pts = build_aprilgrid_object_points(geom, ids);
    MSCAL_CHECK(!pts.ok());
    MSCAL_CHECK_EQ(pts.error().code(), ErrorCode::InvalidArgument);
  }

  // Builder: invalid id rejects.
  {
    std::vector<int> ids = {0, 64};
    auto pts = build_aprilgrid_object_points(geom, ids);
    MSCAL_CHECK(!pts.ok());
  }

  MSCAL_TEST_REPORT("aprilgrid_object_points");
}

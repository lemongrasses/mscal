// Unit tests for M4c target_observations.yaml reader (checkerboard only).

#include "check_macros.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <string>

#include "mscal/calibration/camera_intrinsics/camera_intrinsics_request.hpp"
#include "mscal/calibration/camera_intrinsics/camera_intrinsics_validation.hpp"
#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::ErrorCode;
using mscal::SensorKind;
using mscal::calibration::camera_intrinsics::CameraIntrinsicsCalibrationRequest;
using mscal::calibration::camera_intrinsics::make_camera_intrinsics_request;
using mscal::calibration::camera_intrinsics::read_camera_intrinsics_request_from_target_observations_yaml;
using mscal::calibration::camera_intrinsics::read_target_observations_yaml;
using mscal::calibration::camera_intrinsics::read_target_observations_yaml_from_string;
using mscal::calibration::camera_intrinsics::validate_camera_intrinsics_request;

namespace {

#ifndef MSCAL_TEST_FIXTURE_ROOT
#define MSCAL_TEST_FIXTURE_ROOT "tests/fixtures"
#endif

std::filesystem::path fixture_path(const char* name) {
  return std::filesystem::path{MSCAL_TEST_FIXTURE_ROOT} / "target_observations" /
         name;
}

constexpr const char* kMinimalCornerYaml = R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
frame_count: 1
successful_frame_count: 1
failed_frame_count: 0
observations:
  - frame_index: 0
    frame_path: /tmp/frame.bmp
    timestamp_ns: 0
    target_type: checkerboard
    success: true
    corner_count: 4
    corners:
      - id: 0
        image_x: 10.0
        image_y: 20.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
      - id: 1
        image_x: 50.0
        image_y: 20.0
        object_x: 0.04
        object_y: 0.0
        object_z: 0.0
      - id: 10
        image_x: 10.0
        image_y: 60.0
        object_x: 0.0
        object_y: 0.04
        object_z: 0.0
      - id: 11
        image_x: 50.0
        image_y: 60.0
        object_x: 0.04
        object_y: 0.04
        object_z: 0.0
)";

constexpr const char* kValidHeaderOnly = R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config:
  checkerboard_rows: 7
  checkerboard_cols: 10
  square_size: 0.04
frame_count: 0
successful_frame_count: 0
failed_frame_count: 0
observations: []
)";

CameraIntrinsicsCalibrationRequest read_request_from_string(
    const std::string& yaml, int width = 640, int height = 480) {
  auto doc = read_target_observations_yaml_from_string(yaml);
  MSCAL_CHECK(doc.ok());
  auto req = make_camera_intrinsics_request(doc.value(), width, height, "pinhole");
  MSCAL_CHECK(req.ok());
  return req.value();
}

}  // namespace

int main() {
  const auto minimal_path = fixture_path("checkerboard_minimal.yaml");

  {
    auto doc = read_target_observations_yaml(minimal_path);
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().sensor_id.to_string() == std::string{"camera:cam0"});
    MSCAL_CHECK(doc.value().target_type == std::string{"checkerboard"});
    MSCAL_CHECK_EQ(doc.value().observations.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK_EQ(doc.value().observations[0].point_count(),
                   static_cast<std::size_t>(4));

    auto req = make_camera_intrinsics_request(doc.value(), 640, 480, "pinhole");
    MSCAL_CHECK(req.ok());
    MSCAL_CHECK(req.value().sensor_id.id() == std::string{"cam0"});
    MSCAL_CHECK(req.value().target_type == std::string{"checkerboard"});
    MSCAL_CHECK_EQ(req.value().observations.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(std::abs(req.value().observations[0].image_points_px[0].x() - 120.5) <
                1e-9);
    MSCAL_CHECK(std::abs(req.value().observations[0].object_points_target[1].x() -
                        0.04) < 1e-9);
    MSCAL_CHECK(validate_camera_intrinsics_request(req.value()).ok());
  }

  {
    auto req = read_camera_intrinsics_request_from_target_observations_yaml(
        minimal_path, 640, 480);
    MSCAL_CHECK(req.ok());
    MSCAL_CHECK(req.value().options.at("camera_model") == std::string{"pinhole"});
    MSCAL_CHECK(validate_camera_intrinsics_request(req.value()).ok());
  }

  {
    auto doc = read_target_observations_yaml_from_string(kValidHeaderOnly);
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().observations.empty());
    auto req = make_camera_intrinsics_request(doc.value(), 640, 480);
    MSCAL_CHECK(req.ok());
    MSCAL_CHECK(!validate_camera_intrinsics_request(req.value()).ok());
  }

  {
    auto doc = read_target_observations_yaml_from_string(kMinimalCornerYaml);
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK_EQ(doc.value().observations[0].target_point_ids[2], 10);
    auto req = make_camera_intrinsics_request(doc.value(), 640, 480);
    MSCAL_CHECK(validate_camera_intrinsics_request(req.value()).ok());
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
sensor_id: camera:cam0
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
detector_name: opencv_checkerboard
observations: []
)").ok());
    MSCAL_CHECK_EQ(read_target_observations_yaml_from_string(R"(
schema: wrong.schema.v0
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations: []
)").code(), ErrorCode::SchemaMismatch);
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations: []
)").ok());
  }

  {
    // aprilgrid is supported, but checkerboard-only target_config is missing the
    // required aprilgrid fields, so it must reject (no longer TargetTypeUnsupported).
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: aprilgrid
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations: []
)").ok());
    // genuinely unknown target_type still rejects with TargetTypeUnsupported.
    MSCAL_CHECK_EQ(
        read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: circle_grid
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations: []
)").code(),
        ErrorCode::TargetTypeUnsupported);
  }

  {
    MSCAL_CHECK_EQ(
        read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 0, checkerboard_cols: 10, square_size: 0.04}
observations: []
)").code(),
        ErrorCode::TargetConfigInvalid);
    MSCAL_CHECK_EQ(
        read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: -1, square_size: 0.04}
observations: []
)").code(),
        ErrorCode::TargetConfigInvalid);
    MSCAL_CHECK_EQ(
        read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0}
observations: []
)").code(),
        ErrorCode::TargetConfigInvalid);
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations: {}
)").ok());
  }

  {
    std::string yaml = kMinimalCornerYaml;
    const auto pos = yaml.find("image_x: 10.0");
    yaml.replace(pos, 12, "image_x: .nan");
    MSCAL_CHECK(!read_target_observations_yaml_from_string(yaml).ok());
  }

  {
    std::string yaml = kMinimalCornerYaml;
    const auto pos = yaml.find("object_z: 0.0");
    yaml.replace(pos, 12, "object_z: .inf");
    MSCAL_CHECK(!read_target_observations_yaml_from_string(yaml).ok());
  }

  {
    std::string yaml = kMinimalCornerYaml;
    yaml.replace(yaml.find("id: 10"), 6, "id: 0");
    MSCAL_CHECK(!read_target_observations_yaml_from_string(yaml).ok());
    MSCAL_CHECK(read_target_observations_yaml_from_string(yaml)
                    .error()
                    .message()
                    .find("duplicate") != std::string::npos);
  }

  {
    std::string yaml = kMinimalCornerYaml;
    yaml.replace(yaml.find("corner_count: 4"), 15, "corner_count: 3");
    MSCAL_CHECK(!read_target_observations_yaml_from_string(yaml).ok());
    MSCAL_CHECK(read_target_observations_yaml_from_string(yaml)
                    .error()
                    .message()
                    .find("corner_count") != std::string::npos);
  }

  {
    auto req = read_request_from_string(kValidHeaderOnly, 640, 480);
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    req.image_width = 0;
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
    req = read_request_from_string(kValidHeaderOnly, 640, 480);
    req.image_height = -1;
    MSCAL_CHECK(!validate_camera_intrinsics_request(req).ok());
  }

  {
    auto doc = read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: 0
    target_type: checkerboard
    success: false
    corner_count: 0
    corners: []
)");
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().observations.empty());
  }

  {
    constexpr std::int64_t kEurocNs = 1403708994187836928LL;
    auto doc = read_target_observations_yaml(
        fixture_path("checkerboard_large_timestamp_ns.yaml"));
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK_EQ(doc.value().observations.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(doc.value().observations[0].t.nanoseconds() == kEurocNs);
  }

  {
    constexpr std::int64_t kEurocNs = 1403708994187836928LL;
    auto doc = read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: 1403708994187836928
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)");
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().observations[0].t.nanoseconds() == kEurocNs);
  }

  {
    constexpr std::int64_t kNearMax =
        std::numeric_limits<std::int64_t>::max() - 1;
    std::string yaml = R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: )";
    yaml += std::to_string(kNearMax);
    yaml += R"(
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)";
    auto doc = read_target_observations_yaml_from_string(yaml);
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().observations[0].t.nanoseconds() == kNearMax);
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: 9223372036854775808
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)").ok());
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: -1
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)").ok());
    MSCAL_CHECK(read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: -1
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)")
                    .error()
                    .message()
                    .find(">= 0") != std::string::npos);
  }

  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: opencv_checkerboard
target_type: checkerboard
target_config: {checkerboard_rows: 7, checkerboard_cols: 10, square_size: 0.04}
observations:
  - frame_index: 0
    frame_path: /tmp/f.bmp
    timestamp_ns: not_a_number
    target_type: checkerboard
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
)").ok());
  }

  // --- AprilGrid (M5as) ----------------------------------------------------

  // Valid AprilGrid parse: object points are built from the global corner id.
  {
    auto doc = read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_family: tag36h11
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations:
  - frame_index: 0
    frame_path: /tmp/april.bmp
    timestamp_ns: 1403708994187836928
    target_type: aprilgrid
    success: true
    corner_count: 4
    corners:
      - id: 0
        image_x: 100.0
        image_y: 110.0
      - id: 1
        image_x: 150.0
        image_y: 110.0
      - id: 4
        image_x: 220.0
        image_y: 110.0
      - id: 16
        image_x: 100.0
        image_y: 220.0
)");
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().target_type == std::string{"aprilgrid"});
    MSCAL_CHECK(doc.value().aprilgrid_tag_family == std::string{"tag36h11"});
    MSCAL_CHECK_EQ(doc.value().aprilgrid_tag_rows, 4);
    MSCAL_CHECK_EQ(doc.value().aprilgrid_tag_cols, 4);
    const auto& obs = doc.value().observations[0];
    MSCAL_CHECK_EQ(obs.point_count(), static_cast<std::size_t>(4));
    MSCAL_CHECK(obs.t.nanoseconds() == 1403708994187836928LL);
    // id 0 -> tag 0 corner 0 -> (0,0,0); id 1 -> +tag_size on x.
    MSCAL_CHECK(std::abs(obs.object_points_target[0].x()) < 1e-9);
    MSCAL_CHECK(std::abs(obs.object_points_target[1].x() - 0.1) < 1e-9);
    // id 4 -> tag 1 (col 1) corner 0 -> x0 = pitch = 0.12.
    MSCAL_CHECK(std::abs(obs.object_points_target[2].x() - 0.12) < 1e-9);
    // id 16 -> tag 4 (row 1) corner 0 -> y0 = pitch = 0.12.
    MSCAL_CHECK(std::abs(obs.object_points_target[3].y() - 0.12) < 1e-9);

    auto req = make_camera_intrinsics_request(doc.value(), 640, 480, "pinhole");
    MSCAL_CHECK(req.ok());
    MSCAL_CHECK(req.value().target_type == std::string{"aprilgrid"});
    // aprilgrid must not inject a checkerboard_cols solver option.
    MSCAL_CHECK(req.value().options.find("checkerboard_cols") ==
                req.value().options.end());
  }

  // tag_family is optional and defaults to tag36h11.
  {
    auto doc = read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 2
  aprilgrid_tag_cols: 2
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.3
observations: []
)");
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().aprilgrid_tag_family == std::string{"tag36h11"});
  }

  // Missing required AprilGrid field rejects.
  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_family: tag36h11
  aprilgrid_tag_rows: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations: []
)").ok());
  }

  // Invalid AprilGrid geometry rejects with TargetConfigInvalid.
  {
    MSCAL_CHECK_EQ(read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 0
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations: []
)").code(), ErrorCode::TargetConfigInvalid);
    MSCAL_CHECK_EQ(read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.0
  aprilgrid_tag_spacing: 0.2
observations: []
)").code(), ErrorCode::TargetConfigInvalid);
    MSCAL_CHECK_EQ(read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: -0.1
observations: []
)").code(), ErrorCode::TargetConfigInvalid);
  }

  // Invalid global corner id (out of range for a 2x2 grid -> 16 corners) rejects.
  {
    MSCAL_CHECK_EQ(read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 2
  aprilgrid_tag_cols: 2
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations:
  - frame_index: 0
    frame_path: /tmp/a.bmp
    timestamp_ns: 0
    target_type: aprilgrid
    success: true
    corner_count: 1
    corners:
      - id: 16
        image_x: 1.0
        image_y: 2.0
)").code(), ErrorCode::InvalidArgument);
  }

  // Partial AprilGrid observation (few corners) is allowed.
  {
    auto doc = read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations:
  - frame_index: 0
    frame_path: /tmp/a.bmp
    timestamp_ns: 0
    target_type: aprilgrid
    success: true
    corner_count: 2
    corners:
      - id: 0
        image_x: 1.0
        image_y: 2.0
      - id: 63
        image_x: 3.0
        image_y: 4.0
)");
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK_EQ(doc.value().observations[0].point_count(),
                   static_cast<std::size_t>(2));
  }

  // Duplicate corner id within one AprilGrid view rejects.
  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations:
  - frame_index: 0
    frame_path: /tmp/a.bmp
    timestamp_ns: 0
    target_type: aprilgrid
    success: true
    corner_count: 2
    corners:
      - id: 5
        image_x: 1.0
        image_y: 2.0
      - id: 5
        image_x: 3.0
        image_y: 4.0
)").ok());
  }

  // Non-finite AprilGrid image coordinate rejects.
  {
    MSCAL_CHECK(!read_target_observations_yaml_from_string(R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.1
  aprilgrid_tag_spacing: 0.2
observations:
  - frame_index: 0
    frame_path: /tmp/a.bmp
    timestamp_ns: 0
    target_type: aprilgrid
    success: true
    corner_count: 1
    corners:
      - id: 0
        image_x: .nan
        image_y: 2.0
)").ok());
  }

  // Synthetic fixture parses and yields a valid calibration request.
  {
    auto doc = read_target_observations_yaml(fixture_path("aprilgrid_synthetic.yaml"));
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().target_type == std::string{"aprilgrid"});
    MSCAL_CHECK(doc.value().observations.size() >= static_cast<std::size_t>(3));
    auto req = make_camera_intrinsics_request(doc.value(), 640, 480);
    MSCAL_CHECK(req.ok());
    MSCAL_CHECK(validate_camera_intrinsics_request(req.value()).ok());
  }

  MSCAL_TEST_REPORT("target_observations_reader");
}

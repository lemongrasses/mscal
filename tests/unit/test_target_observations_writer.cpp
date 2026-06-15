// Unit tests for M5as target_observations.yaml writer (checkerboard + aprilgrid).

#include "check_macros.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include "mscal/calibration/camera_intrinsics/target_observations_reader.hpp"
#include "mscal/calibration/camera_intrinsics/target_observations_writer.hpp"

using mscal::calibration::camera_intrinsics::read_target_observations_yaml;
using mscal::calibration::camera_intrinsics::read_target_observations_yaml_from_string;
using mscal::calibration::camera_intrinsics::save_target_observations_yaml;
using mscal::calibration::camera_intrinsics::TargetObservationsYamlDocument;

namespace {

constexpr const char* kCheckerboardYaml = R"(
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
    timestamp_ns: 123456789
    target_type: checkerboard
    success: true
    corner_count: 2
    corners:
      - id: 0
        image_x: 10.0
        image_y: 20.0
        object_x: 0.0
        object_y: 0.0
        object_z: 0.0
      - id: 11
        image_x: 50.0
        image_y: 60.0
        object_x: 0.04
        object_y: 0.04
        object_z: 0.0
)";

constexpr const char* kAprilGridYaml = R"(
schema: mscal.target_observations.v1
sensor_id: camera:cam0
detector_name: synthetic_fixture
target_type: aprilgrid
target_config:
  aprilgrid_tag_family: tag36h11
  aprilgrid_tag_rows: 4
  aprilgrid_tag_cols: 4
  aprilgrid_tag_size_m: 0.088
  aprilgrid_tag_spacing: 0.3
frame_count: 1
successful_frame_count: 1
failed_frame_count: 0
observations:
  - frame_index: 0
    frame_path: /tmp/april.bmp
    timestamp_ns: 1403708994187836928
    target_type: aprilgrid
    success: true
    corner_count: 3
    corners:
      - id: 0
        image_x: 100.0
        image_y: 110.0
      - id: 5
        image_x: 200.0
        image_y: 120.0
      - id: 62
        image_x: 300.0
        image_y: 250.0
)";

std::filesystem::path temp_yaml(const char* tag) {
  return std::filesystem::temp_directory_path() /
         (std::string{"mscal_to_writer_"} + tag + ".yaml");
}

bool close(double a, double b) { return std::abs(a - b) < 1e-9; }

void check_roundtrip(const TargetObservationsYamlDocument& a,
                     const TargetObservationsYamlDocument& b) {
  MSCAL_CHECK(a.schema == b.schema);
  MSCAL_CHECK(a.target_type == b.target_type);
  MSCAL_CHECK(a.sensor_id.to_string() == b.sensor_id.to_string());
  MSCAL_CHECK_EQ(a.observations.size(), b.observations.size());
  for (std::size_t i = 0; i < a.observations.size(); ++i) {
    const auto& oa = a.observations[i];
    const auto& ob = b.observations[i];
    MSCAL_CHECK_EQ(oa.point_count(), ob.point_count());
    MSCAL_CHECK(a.observation_frame_indices[i] == b.observation_frame_indices[i]);
    MSCAL_CHECK(a.observation_frame_paths[i] == b.observation_frame_paths[i]);
    MSCAL_CHECK(oa.t.nanoseconds() == ob.t.nanoseconds());
    for (std::size_t j = 0; j < oa.point_count(); ++j) {
      MSCAL_CHECK_EQ(oa.target_point_ids[j], ob.target_point_ids[j]);
      MSCAL_CHECK(close(oa.image_points_px[j].x(), ob.image_points_px[j].x()));
      MSCAL_CHECK(close(oa.image_points_px[j].y(), ob.image_points_px[j].y()));
      MSCAL_CHECK(close(oa.object_points_target[j].x(), ob.object_points_target[j].x()));
      MSCAL_CHECK(close(oa.object_points_target[j].y(), ob.object_points_target[j].y()));
      MSCAL_CHECK(close(oa.object_points_target[j].z(), ob.object_points_target[j].z()));
    }
  }
}

}  // namespace

int main() {
  // Checkerboard round-trip: reader -> writer -> reader.
  {
    auto doc = read_target_observations_yaml_from_string(kCheckerboardYaml);
    MSCAL_CHECK(doc.ok());
    const auto path = temp_yaml("cb");
    MSCAL_CHECK(save_target_observations_yaml(doc.value(), path).ok());
    auto doc2 = read_target_observations_yaml(path);
    MSCAL_CHECK(doc2.ok());
    MSCAL_CHECK_EQ(doc2.value().checkerboard_rows, 7);
    MSCAL_CHECK_EQ(doc2.value().checkerboard_cols, 10);
    MSCAL_CHECK(close(doc2.value().square_size, 0.04));
    check_roundtrip(doc.value(), doc2.value());
    std::remove(path.string().c_str());
  }

  // AprilGrid round-trip preserves config + observations.
  {
    auto doc = read_target_observations_yaml_from_string(kAprilGridYaml);
    MSCAL_CHECK(doc.ok());
    MSCAL_CHECK(doc.value().target_type == std::string{"aprilgrid"});
    MSCAL_CHECK(doc.value().aprilgrid_tag_family == std::string{"tag36h11"});
    MSCAL_CHECK_EQ(doc.value().aprilgrid_tag_rows, 4);
    MSCAL_CHECK_EQ(doc.value().aprilgrid_tag_cols, 4);
    MSCAL_CHECK(close(doc.value().aprilgrid_tag_size_m, 0.088));
    MSCAL_CHECK(close(doc.value().aprilgrid_tag_spacing, 0.3));
    // Object points are built from the global corner id (id 5 = tag 1, corner 1).
    // pitch = 0.088 * 1.3 = 0.1144; tag 1 col 1 -> x0 = 0.1144; corner 1 = +size.
    MSCAL_CHECK(close(doc.value().observations[0].object_points_target[0].x(), 0.0));
    MSCAL_CHECK(close(doc.value().observations[0].object_points_target[1].x(),
                      0.1144 + 0.088));

    const auto path = temp_yaml("april");
    MSCAL_CHECK(save_target_observations_yaml(doc.value(), path).ok());
    auto doc2 = read_target_observations_yaml(path);
    MSCAL_CHECK(doc2.ok());
    MSCAL_CHECK(doc2.value().target_type == std::string{"aprilgrid"});
    MSCAL_CHECK(doc2.value().aprilgrid_tag_family == std::string{"tag36h11"});
    MSCAL_CHECK_EQ(doc2.value().aprilgrid_tag_rows, 4);
    MSCAL_CHECK_EQ(doc2.value().aprilgrid_tag_cols, 4);
    MSCAL_CHECK(close(doc2.value().aprilgrid_tag_size_m, 0.088));
    MSCAL_CHECK(close(doc2.value().aprilgrid_tag_spacing, 0.3));
    MSCAL_CHECK(doc2.value().observations[0].t.nanoseconds() == 1403708994187836928LL);
    check_roundtrip(doc.value(), doc2.value());
    std::remove(path.string().c_str());
  }

  MSCAL_TEST_REPORT("target_observations_writer");
}

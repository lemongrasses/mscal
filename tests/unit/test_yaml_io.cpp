// Round-trip ArtifactIndex, ImuNoiseRequest, CameraIntrinsicsRequest
// through the public YAML I/O surface. yaml-cpp must NOT be visible here.

#include "check_macros.hpp"

#include "mscal/calibration/request.hpp"
#include "mscal/io/yaml_io.hpp"
#include "mscal/reports/artifact_index.hpp"

#include <string>
#include <variant>

using namespace mscal;

namespace {

ArtifactIndex make_artifacts() {
  ArtifactIndex a;
  a.run_id = "run_xyz";
  a.out_dir = "./out/run_xyz";
  a.named["result"]      = "result.yaml";
  a.named["quality"]     = "quality.yaml";
  a.named["diagnostics"] = "diagnostics.yaml";
  ArtifactEntry e;
  e.name = "allan_gyro_x"; e.path = "allan_gyro_x.csv";
  e.mime = "text/csv";     e.description = "gyro x curve";
  a.extras.push_back(e);
  return a;
}

ImuNoiseRequest make_imu_request() {
  ImuNoiseRequest r;
  r.sensor_id = SensorId{SensorKind::Imu, "imu0"};
  r.csv_path = "/tmp/imu.csv";
  r.allan.min_tau_s = 0.02;
  r.allan.max_tau_s = 500.0;
  r.allan.tau_points_per_decade = 60;
  r.allan.use_overlapping = false;
  r.quality_profile = "relaxed_sample_validation";
  r.out_dir = "/tmp/out_imu";
  return r;
}

CameraIntrinsicsRequest make_cam_request() {
  CameraIntrinsicsRequest r;
  r.camera_id = SensorId{SensorKind::Camera, "cam0"};
  r.image_dir = "/tmp/cam0";
  r.image_timestamps_csv = "/tmp/cam0/data.csv";
  r.model = CameraModel::PinholeEquidistant;
  AprilGridConfig agc;
  agc.tag_family = "tag36h11";
  agc.tag_rows = 6; agc.tag_cols = 6;
  agc.tag_size_m = 0.066; agc.tag_spacing = 0.303;
  agc.min_detected_tags = 8;
  r.target = agc;
  r.quality_profile = "relaxed_sample_validation";
  r.out_dir = "/tmp/out_cam";
  return r;
}

}  // namespace

int main() {
  // ---- ArtifactIndex round-trip --------------------------------------------
  {
    ArtifactIndex a = make_artifacts();
    auto yaml = io::save_artifact_index_to_string(a);
    MSCAL_CHECK(yaml.ok());

    auto loaded = io::load_artifact_index_from_string(yaml.value());
    MSCAL_CHECK(loaded.ok());
    const ArtifactIndex& b = loaded.value();
    MSCAL_CHECK(b.schema  == a.schema);
    MSCAL_CHECK(b.run_id  == a.run_id);
    MSCAL_CHECK(b.out_dir == a.out_dir);
    MSCAL_CHECK_EQ(b.named.size(), a.named.size());
    MSCAL_CHECK(b.named.at("result")      == "result.yaml");
    MSCAL_CHECK(b.named.at("diagnostics") == "diagnostics.yaml");
    MSCAL_CHECK_EQ(b.extras.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(b.extras[0].name == "allan_gyro_x");
    MSCAL_CHECK(b.extras[0].mime == "text/csv");

    // Reject obviously broken schema.
    auto bad = io::load_artifact_index_from_string(
        "schema: not.the.right.one\nrun_id: x\n");
    MSCAL_CHECK(!bad.ok());
    MSCAL_CHECK_EQ(bad.code(), ErrorCode::SchemaMismatch);
  }

  // ---- ImuNoiseRequest round-trip ------------------------------------------
  {
    ImuNoiseRequest r = make_imu_request();
    auto yaml = io::save_imu_noise_request_to_string(r);
    MSCAL_CHECK(yaml.ok());

    auto loaded = io::load_imu_noise_request_from_string(yaml.value());
    MSCAL_CHECK(loaded.ok());
    const ImuNoiseRequest& b = loaded.value();
    MSCAL_CHECK(b.calibration_type == r.calibration_type);
    MSCAL_CHECK(b.sensor_id.id()   == r.sensor_id.id());
    MSCAL_CHECK_EQ(b.sensor_id.kind(), SensorKind::Imu);
    MSCAL_CHECK(b.csv_path == r.csv_path);
    MSCAL_CHECK_NEAR(b.allan.min_tau_s, r.allan.min_tau_s, 1e-12);
    MSCAL_CHECK_NEAR(b.allan.max_tau_s, r.allan.max_tau_s, 1e-9);
    MSCAL_CHECK_EQ(b.allan.tau_points_per_decade, r.allan.tau_points_per_decade);
    MSCAL_CHECK_EQ(b.allan.use_overlapping, r.allan.use_overlapping);
    MSCAL_CHECK(b.quality_profile == r.quality_profile);
    MSCAL_CHECK(b.out_dir         == r.out_dir);

    // Polymorphic dispatch through CalibrationRequest also works.
    CalibrationRequest any{r};
    auto any_yaml = io::save_calibration_request_to_string(any);
    MSCAL_CHECK(any_yaml.ok());
    auto loaded_any = io::load_calibration_request_from_string(any_yaml.value());
    MSCAL_CHECK(loaded_any.ok());
    MSCAL_CHECK(std::holds_alternative<ImuNoiseRequest>(loaded_any.value()));
  }

  // ---- CameraIntrinsicsRequest round-trip ----------------------------------
  {
    CameraIntrinsicsRequest r = make_cam_request();
    auto yaml = io::save_camera_intrinsics_request_to_string(r);
    MSCAL_CHECK(yaml.ok());

    auto loaded = io::load_camera_intrinsics_request_from_string(yaml.value());
    MSCAL_CHECK(loaded.ok());
    const CameraIntrinsicsRequest& b = loaded.value();
    MSCAL_CHECK(b.calibration_type == r.calibration_type);
    MSCAL_CHECK(b.camera_id.id()   == r.camera_id.id());
    MSCAL_CHECK_EQ(b.camera_id.kind(), SensorKind::Camera);
    MSCAL_CHECK(b.image_dir            == r.image_dir);
    MSCAL_CHECK(b.image_timestamps_csv == r.image_timestamps_csv);
    MSCAL_CHECK_EQ(b.model, CameraModel::PinholeEquidistant);
    MSCAL_CHECK_EQ(target_type_of(b.target), TargetType::AprilGrid);

    const auto& agc_a = std::get<AprilGridConfig>(r.target);
    const auto& agc_b = std::get<AprilGridConfig>(b.target);
    MSCAL_CHECK(agc_b.tag_family == agc_a.tag_family);
    MSCAL_CHECK_EQ(agc_b.tag_rows, agc_a.tag_rows);
    MSCAL_CHECK_EQ(agc_b.tag_cols, agc_a.tag_cols);
    MSCAL_CHECK_NEAR(agc_b.tag_size_m,  agc_a.tag_size_m,  1e-12);
    MSCAL_CHECK_NEAR(agc_b.tag_spacing, agc_a.tag_spacing, 1e-12);
    MSCAL_CHECK_EQ(agc_b.min_detected_tags, agc_a.min_detected_tags);
    MSCAL_CHECK(b.quality_profile == r.quality_profile);
    MSCAL_CHECK(b.out_dir         == r.out_dir);

    // CheckerboardConfig round-trip.
    r.target = CheckerboardConfig{7, 10, 0.04};
    auto yaml2 = io::save_camera_intrinsics_request_to_string(r);
    MSCAL_CHECK(yaml2.ok());
    auto loaded2 = io::load_camera_intrinsics_request_from_string(yaml2.value());
    MSCAL_CHECK(loaded2.ok());
    MSCAL_CHECK_EQ(target_type_of(loaded2.value().target), TargetType::Checkerboard);
    const auto& cb = std::get<CheckerboardConfig>(loaded2.value().target);
    MSCAL_CHECK_EQ(cb.rows, 7);
    MSCAL_CHECK_EQ(cb.cols, 10);
    MSCAL_CHECK_NEAR(cb.square_size_m, 0.04, 1e-12);
  }

  // ---- Polymorphic loader rejects unknown calibration_type -----------------
  {
    auto bad = io::load_calibration_request_from_string(
        "schema: mscal.calibration_request.v1\n"
        "calibration_type: nonsense\nmode: offline\n");
    MSCAL_CHECK(!bad.ok());
    MSCAL_CHECK_EQ(bad.code(), ErrorCode::SchemaMismatch);
  }

  MSCAL_TEST_REPORT("yaml_io");
}

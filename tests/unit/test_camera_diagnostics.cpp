// Unit tests for format-neutral camera dataset diagnostics (M3d).

#include "check_macros.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"
#include "mscal/adapters/common/camera_adapter_metadata.hpp"
#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/adapters/common/camera_diagnostics_builder.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::CameraFrame;
using mscal::ImageRef;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::Timestamp;
using mscal::adapters::camera_image_folder::CameraImageFolderReader;
using mscal::adapters::common::CameraAdapterMetadata;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::CameraDataset;
using mscal::adapters::common::CameraDatasetDiagnostics;
using mscal::adapters::common::build_camera_diagnostics;

namespace fs = std::filesystem;

namespace {

bool warning_has(const CameraDatasetDiagnostics& d, const char* sub) {
  for (const auto& w : d.warnings) {
    if (w.find(sub) != std::string::npos) return true;
  }
  return false;
}

CameraDataset placeholder_dataset(std::size_t n) {
  CameraDataset ds;
  ds.sensor_id = SensorId{SensorKind::Camera, "cam0"};
  ds.metadata.adapter_name    = "camera_image_folder";
  ds.metadata.detected_format = "image_folder";
  ds.metadata.input_path      = "/tmp/placeholder";
  ds.metadata.warnings.push_back("timestamps_not_provided");
  ds.metadata.frame_count     = static_cast<std::int64_t>(n);
  for (std::size_t i = 0; i < n; ++i) {
    CameraFrame f;
    f.camera_id   = ds.sensor_id;
    f.t           = Timestamp::from_nanoseconds(static_cast<std::int64_t>(i));
    f.image.path  = "/tmp/placeholder/frame_" + std::to_string(i) + ".png";
    ds.frames.push_back(f);
  }
  return ds;
}

CameraDataset timed_dataset(const std::vector<double>& times_s) {
  CameraDataset ds;
  ds.sensor_id = SensorId{SensorKind::Camera, "cam0"};
  ds.metadata.adapter_name         = "camera_image_folder";
  ds.metadata.detected_format      = "image_folder";
  ds.metadata.input_path           = "/tmp/timed";
  ds.metadata.timestamp_source     = std::string{"sidecar_csv"};
  ds.metadata.timestamp_file       = "/tmp/timed/t.csv";
  ds.metadata.timestamp_unit_inferred = "s";
  ds.metadata.frame_count          =
      static_cast<std::int64_t>(times_s.size());
  for (std::size_t i = 0; i < times_s.size(); ++i) {
    CameraFrame f;
    f.camera_id  = ds.sensor_id;
    f.t          = Timestamp::from_seconds(times_s[i]);
    f.image.path = "/tmp/timed/f" + std::to_string(i) + ".png";
    ds.frames.push_back(f);
  }
  return ds;
}

fs::path make_temp_dir(const char* suffix) {
  const auto base = fs::temp_directory_path() /
                    (std::string{"mscal_cam_diag_"} + suffix);
  std::error_code ec;
  fs::create_directories(base, ec);
  return base;
}

void touch(const fs::path& p) {
  std::ofstream f{p, std::ios::binary};
  f.put('x');
}

}  // namespace

int main() {
  // 1. Placeholder timestamps.
  {
    const auto ds = placeholder_dataset(5);
    const auto d  = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(!d.timestamps_provided);
    MSCAL_CHECK(d.timestamps_placeholder);
    MSCAL_CHECK_EQ(d.frame_count, static_cast<long long>(5));
    MSCAL_CHECK_NEAR(d.duration_s, 0.0, 1e-12);
    MSCAL_CHECK_NEAR(d.median_dt_s, 0.0, 1e-12);
    MSCAL_CHECK_NEAR(d.sample_rate_hz, 0.0, 1e-12);
    MSCAL_CHECK_NEAR(d.max_gap_s, 0.0, 1e-12);
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(0));
    MSCAL_CHECK(warning_has(d, "timestamps_are_placeholder"));
  }

  // 2. Regular sidecar intervals.
  {
    const auto ds = timed_dataset({0.0, 0.01, 0.02, 0.03});
    const auto d  = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(d.timestamps_provided);
    MSCAL_CHECK(!d.timestamps_placeholder);
    MSCAL_CHECK_NEAR(d.duration_s, 0.03, 1e-12);
    MSCAL_CHECK_NEAR(d.median_dt_s, 0.01, 1e-12);
    MSCAL_CHECK_NEAR(d.mean_dt_s, 0.01, 1e-12);
    MSCAL_CHECK_NEAR(d.sample_rate_hz, 100.0, 1e-6);
    MSCAL_CHECK_NEAR(d.max_gap_s, 0.01, 1e-12);
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(0));
    MSCAL_CHECK(d.timestamp_monotonic);
  }

  // 3. One gap (median_dt=0.01 → threshold 0.02; dt=0.08 exceeds it).
  {
    const auto ds = timed_dataset({0.0, 0.01, 0.02, 0.1});
    const auto d  = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK_NEAR(d.max_gap_s, 0.08, 1e-12);
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(1));
  }

  // 4. Duplicate timestamps.
  {
    auto ds = timed_dataset({0.0, 0.01, 0.01});
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(d.duplicate_timestamp_count > 0);
    MSCAL_CHECK(!d.timestamp_monotonic);
  }

  // 5. Non-monotonic timestamps.
  {
    auto ds = timed_dataset({0.0, 0.02, 0.01});
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(d.non_monotonic_count > 0);
    MSCAL_CHECK(!d.timestamp_monotonic);
  }

  // 6. Single frame.
  {
    const auto ds = timed_dataset({1.0});
    const auto d  = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK_EQ(d.frame_count, static_cast<long long>(1));
    MSCAL_CHECK_NEAR(d.duration_s, 0.0, 1e-12);
    MSCAL_CHECK_NEAR(d.sample_rate_hz, 0.0, 1e-12);
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(0));
  }

  // 7. Empty dataset.
  {
    CameraDataset ds;
    ds.metadata.adapter_name = "camera_image_folder";
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK_EQ(d.frame_count, static_cast<long long>(0));
    MSCAL_CHECK_NEAR(d.duration_s, 0.0, 1e-12);
    MSCAL_CHECK(warning_has(d, "empty camera dataset"));
  }

  // 8. Extension counts (case normalization).
  {
    CameraDataset ds;
    ds.sensor_id = SensorId{SensorKind::Camera, "cam0"};
    ds.metadata.warnings.push_back("timestamps_not_provided");
    CameraFrame a, b;
    a.camera_id = ds.sensor_id;
    b.camera_id = ds.sensor_id;
    a.image.path = "/d/a.PNG";
    b.image.path = "/d/b.jpg";
    ds.frames = {a, b};
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK_EQ(d.image_extension_counts.at(".png"),
                   static_cast<long long>(1));
    MSCAL_CHECK_EQ(d.image_extension_counts.at(".jpg"),
                   static_cast<long long>(1));
  }

  // 9. Metadata propagation.
  {
    CameraDataset ds = placeholder_dataset(1);
    ds.metadata.adapter_name            = "camera_image_folder";
    ds.metadata.detected_format         = "image_folder";
    ds.metadata.input_path              = "/data/cam";
    ds.metadata.warnings.push_back("adapter warning");
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(d.adapter_name == std::string{"camera_image_folder"});
    MSCAL_CHECK(d.detected_format == std::string{"image_folder"});
    MSCAL_CHECK(d.input_path == std::string{"/data/cam"});
    MSCAL_CHECK(warning_has(d, "adapter warning"));
    MSCAL_CHECK(warning_has(d, "timestamps_not_provided"));
  }

  {
    auto ds = timed_dataset({0.0, 0.1});
    ds.metadata.timestamp_source         = "sidecar_csv";
    ds.metadata.timestamp_file           = "/data/times.csv";
    ds.metadata.timestamp_unit_inferred  = "s";
    const auto d = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(d.timestamp_source == std::string{"sidecar_csv"});
    MSCAL_CHECK(d.timestamp_file == std::string{"/data/times.csv"});
    MSCAL_CHECK(d.timestamp_unit_inferred == std::string{"s"});
  }

  // 10. Integration: image_folder + sidecar.
  {
    const auto dir = make_temp_dir("integration");
    touch(dir / "a.png");
    touch(dir / "b.png");
    std::ofstream{(dir / "t.csv")} << "filename,t\na.png,0\nb.png,0.05\n";
    CameraImageFolderReader reader;
    CameraDataSourceConfig cfg;
    cfg.input_path       = dir;
    cfg.sensor_id        = "cam0";
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto loaded = reader.read(cfg);
    MSCAL_CHECK(loaded.ok());
    const auto d = build_camera_diagnostics(loaded.value(),
                                            loaded.value().metadata);
    MSCAL_CHECK_EQ(d.frame_count, static_cast<long long>(2));
    MSCAL_CHECK(d.timestamps_provided);
    MSCAL_CHECK_NEAR(d.duration_s, 0.05, 1e-12);
    MSCAL_CHECK_NEAR(d.median_dt_s, 0.05, 1e-12);
    MSCAL_CHECK_NEAR(d.sample_rate_hz, 20.0, 1e-6);
    fs::remove_all(dir);
  }

  MSCAL_TEST_REPORT("camera_diagnostics");
}

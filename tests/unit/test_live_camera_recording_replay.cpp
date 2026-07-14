// M8c keystone replay E2E: FakeLiveCameraSource → Camera recording
// pipeline → finalized recording → EXISTING image_folder adapter (sidecar
// CSV) → dataset inspection. No custom replay adapter anywhere.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <unistd.h>

#include <opencv2/imgcodecs.hpp>

#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"
#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/adapters/common/camera_diagnostics_builder.hpp"
#include "mscal/sources/live_fakes/fake_live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::adapters::camera_image_folder::register_camera_image_folder_adapter;
using mscal::adapters::common::build_camera_diagnostics;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::load_camera_dataset;
using mscal::sources::live_fakes::FakeLiveCameraScript;
using mscal::sources::live_fakes::FakeLiveCameraSource;
using mscal::sources::live_recording::CameraRecordingConfig;
using mscal::sources::live_recording::CameraRecordingSession;
using mscal::sources::live_recording::CameraRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8c_replay_" + std::to_string(::getpid()) +
                      "_" + std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p / "camera" / "recording";
}

// Records `script` to a fresh workspace and finalizes; returns the session
// directory paths through the out-params.
bool record(FakeLiveCameraScript script, std::size_t queue_capacity,
            fs::path* images_dir, fs::path* sidecar) {
  FakeLiveCameraSource src{std::move(script)};
  LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.recording_queue_capacity = queue_capacity;
  if (!src.configure(cfg).ok() || !src.open().ok() || !src.start().ok()) {
    return false;
  }
  CameraRecordingSession rec{CameraRecordingConfig{fresh_dir()}};
  if (!rec.start(src).ok()) return false;
  src.allow_all();
  if (!src.wait_for_production_end()) return false;
  if (!rec.stop_and_finalize().ok()) return false;
  if (rec.state() != CameraRecordingState::Finalized) return false;
  *images_dir = rec.images_dir();
  *sidecar    = rec.sidecar_path();
  return true;
}

}  // namespace

int main() {
  // --- keystone: Gray8 recording read back by the image_folder adapter ---
  {
    FakeLiveCameraScript script;
    script.frame_count               = 6;
    script.width                     = 8;
    script.height                    = 6;
    script.first_device_timestamp_ns = 1'000'000'000;
    script.frame_interval_ns         = 33'000'000;
    script.capabilities.has_device_timestamps = true;

    fs::path images_dir, sidecar;
    MSCAL_CHECK(record(script, 64, &images_dir, &sidecar));

    CameraAdapterRegistry reg;
    register_camera_image_folder_adapter(reg);

    CameraDataSourceConfig cfg;
    cfg.input_path       = images_dir;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "image_folder";
    cfg.timestamp_source = std::string{"sidecar_csv"};
    cfg.timestamp_file   = sidecar;

    auto loaded = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    const auto& ds = loaded.value();

    // Expected frame count and stable (capture) order.
    MSCAL_CHECK_EQ(ds.frames.size(), std::size_t{6});
    MSCAL_CHECK(ds.metadata.adapter_name == "camera_image_folder");
    MSCAL_CHECK(ds.metadata.timestamp_unit_inferred == "ns");
    for (std::size_t i = 0; i < ds.frames.size(); ++i) {
      const std::int64_t expected_ns =
          1'000'000'000 + static_cast<std::int64_t>(i) * 33'000'000;
      MSCAL_CHECK_EQ(ds.frames[i].t.nanoseconds(), expected_ns);
      MSCAL_CHECK_EQ(ds.frames[i].image.format, mscal::ImageFormat::Png);
      // Filenames sort in capture order by construction.
      const std::string name =
          fs::path(ds.frames[i].image.path).filename().string();
      MSCAL_CHECK(name.find("frame_000000000" + std::to_string(i)) == 0);
    }

    // Image dimensions and exact pixel bytes survive the round trip.
    const cv::Mat img0 =
        cv::imread(ds.frames[0].image.path, cv::IMREAD_GRAYSCALE);
    MSCAL_CHECK(!img0.empty());
    MSCAL_CHECK_EQ(img0.cols, 8);
    MSCAL_CHECK_EQ(img0.rows, 6);
    bool bytes_ok = true;
    for (int k = 0; k < img0.cols * img0.rows; ++k) {
      const auto expected = static_cast<std::uint8_t>(
          (0u + static_cast<unsigned>(k)) & 0xFFu);
      if (img0.data[k] != expected) bytes_ok = false;
    }
    MSCAL_CHECK(bytes_ok);

    // Dataset inspection via the existing diagnostics builder.
    const auto diag = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK_EQ(diag.frame_count, std::int64_t{6});
    MSCAL_CHECK(diag.timestamps_provided);
    MSCAL_CHECK(!diag.timestamps_placeholder);
    MSCAL_CHECK(diag.timestamp_monotonic);
    MSCAL_CHECK_EQ(diag.duplicate_timestamp_count, std::int64_t{0});
    MSCAL_CHECK_EQ(diag.first_timestamp_ns, std::int64_t{1'000'000'000});
    MSCAL_CHECK_EQ(diag.last_timestamp_ns,
                   std::int64_t{1'000'000'000 + 5 * 33'000'000});
    MSCAL_CHECK_NEAR(diag.sample_rate_hz, 1.0e9 / 33.0e6, 0.5);
  }

  // --- repaired timestamps stay monotonic for the adapter ----------------
  {
    FakeLiveCameraScript script;
    script.frame_count               = 4;
    script.first_device_timestamp_ns = 1000;
    script.frame_interval_ns         = 100;
    script.device_timestamp_overrides = {{2, 900}};  // regression → repair
    fs::path images_dir, sidecar;
    MSCAL_CHECK(record(script, 64, &images_dir, &sidecar));

    CameraAdapterRegistry reg;
    register_camera_image_folder_adapter(reg);
    CameraDataSourceConfig cfg;
    cfg.input_path       = images_dir;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "image_folder";
    cfg.timestamp_source = std::string{"sidecar_csv"};
    cfg.timestamp_file   = sidecar;
    auto loaded = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());  // adapter enforces monotonicity — repair held
    MSCAL_CHECK_EQ(loaded.value().frames[2].t.nanoseconds(),
                   std::int64_t{1200});
  }

  // --- Bgr8 and Rgb8 payloads encode/decode losslessly --------------------
  {
    FakeLiveCameraScript script;
    script.frame_count  = 1;
    script.width        = 4;
    script.height       = 3;
    script.pixel_format = LivePixelFormat::Bgr8;
    fs::path images_dir, sidecar;
    MSCAL_CHECK(record(script, 8, &images_dir, &sidecar));
    const auto names = fs::directory_iterator(images_dir);
    const cv::Mat img =
        cv::imread((*names).path().string(), cv::IMREAD_COLOR);
    MSCAL_CHECK(!img.empty());
    MSCAL_CHECK_EQ(img.cols, 4);
    MSCAL_CHECK_EQ(img.rows, 3);
    bool bytes_ok = true;
    for (int k = 0; k < 4 * 3 * 3; ++k) {
      if (img.data[k] !=
          static_cast<std::uint8_t>(static_cast<unsigned>(k) & 0xFFu)) {
        bytes_ok = false;
      }
    }
    MSCAL_CHECK(bytes_ok);  // BGR payload stored byte-exact
  }
  {
    FakeLiveCameraScript script;
    script.frame_count  = 1;
    script.width        = 4;
    script.height       = 3;
    script.pixel_format = LivePixelFormat::Rgb8;
    fs::path images_dir, sidecar;
    MSCAL_CHECK(record(script, 8, &images_dir, &sidecar));
    const auto names = fs::directory_iterator(images_dir);
    const cv::Mat img =
        cv::imread((*names).path().string(), cv::IMREAD_COLOR);
    MSCAL_CHECK(!img.empty());
    // RGB payload was converted to BGR on write: each pixel's channels are
    // swapped relative to the raw pattern.
    bool bytes_ok = true;
    for (int px = 0; px < 4 * 3; ++px) {
      const int base = px * 3;
      const auto expect = [&](int offset) {
        return static_cast<std::uint8_t>(
            static_cast<unsigned>(base + offset) & 0xFFu);
      };
      if (img.data[base + 0] != expect(2) ||  // B ← payload R-slot swap
          img.data[base + 1] != expect(1) ||
          img.data[base + 2] != expect(0)) {
        bytes_ok = false;
      }
    }
    MSCAL_CHECK(bytes_ok);
  }

  MSCAL_TEST_REPORT("unit_live_camera_recording_replay");
}

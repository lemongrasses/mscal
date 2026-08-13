// M8h: PylonLiveCameraSource lifecycle, pixel-format mapping, timestamp
// mapping, and the keystone replay path (pylon grab -> M8c
// CameraRecordingSession -> EXISTING image_folder adapter). No physical
// Basler camera is used or required: automated coverage drives the real
// pylon SDK against its camera EMULATOR transport (PYLON_CAMEMU), set in the
// test environment by CMake. The emulator grabs real frames through the same
// CInstantCamera/RetrieveResult path a physical device uses.
//
// Emulator-known limits honestly reflected here: it delivers Mono8 by
// default (and BGR8/RGB8 when requested), reports GetTimeStamp()==0 (no
// device timestamp -> host-time selection), and exposes no PTP node.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>

#include <unistd.h>

#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"
#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/sources/live_basler_pylon/pylon_live_camera_source.hpp"
#include "mscal/sources/live_common/live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::adapters::camera_image_folder::register_camera_image_folder_adapter;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::load_camera_dataset;
using mscal::sources::live_basler_pylon::PylonLiveCameraSource;
using mscal::sources::live_recording::CameraRecordingConfig;
using mscal::sources::live_recording::CameraRecordingSession;
using mscal::sources::live_recording::CameraRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8h_pylon_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

LiveCameraSourceConfig base_config(const std::string& device,
                                   LivePixelFormat fmt = LivePixelFormat::Gray8,
                                   std::size_t queue_capacity = 64) {
  LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.pixel_format             = fmt;
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

}  // namespace

int main() {
  // --- lifecycle: configure -> open -> start -> grab -> stop -> reset -----
  {
    PylonLiveCameraSource src;
    MSCAL_CHECK(src.state() == LiveSourceState::Unconfigured);

    MSCAL_CHECK(src.configure(base_config("camemu://0")).ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Ready);

    // Capabilities are evidence-based: the emulator has no PTP node.
    const LiveCameraCapabilities caps = src.capabilities();
    MSCAL_CHECK(caps.has_device_discovery);
    MSCAL_CHECK(!caps.has_synchronized_timestamps);

    // Metadata mapping: model/serial come from the device info.
    const LiveSourceInfo info = src.info();
    MSCAL_CHECK(!info.device_description.empty());
    MSCAL_CHECK(info.backend_name == "basler_pylon");

    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Capturing);

    MSCAL_CHECK(src.wait_for_frames(3));
    MSCAL_CHECK(src.stats().received_from_backend >= 3);

    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Stopped);

    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);
  }

  // --- illegal transitions are rejected with structured errors -----------
  {
    PylonLiveCameraSource src;
    MSCAL_CHECK(!src.open().ok());   // open() before configure()
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    MSCAL_CHECK(src.configure(base_config("camemu://0")).ok());
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(!src.configure(base_config("camemu://0")).ok());  // while Capturing
    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK(!src.reset().ok());  // Configured -> reset(): illegal
  }

  // --- open failure on an invalid device index ---------------------------
  {
    PylonLiveCameraSource src;
    // Emulator exposes a small, fixed device count; a very high index fails.
    MSCAL_CHECK(src.configure(base_config("9999")).ok());
    const auto status = src.open();
    MSCAL_CHECK(!status.ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());
  }

  // --- pixel-format + timestamp mapping: Mono8 -> Gray8, host timestamps --
  {
    PylonLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config("camemu://0",
                                          LivePixelFormat::Gray8)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_frames(4));
    MSCAL_CHECK(src.stop().ok());

    std::int64_t previous_ns = -1;
    int popped = 0;
    for (;;) {
      auto frame = src.recording_queue().try_pop();
      if (!frame.has_value()) break;
      MSCAL_CHECK(frame->pixel_format == LivePixelFormat::Gray8);
      MSCAL_CHECK(frame->payload != nullptr);
      MSCAL_CHECK(frame->width > 0 && frame->height > 0);
      MSCAL_CHECK_EQ(frame->payload->size(),
                    static_cast<std::size_t>(frame->width) *
                        static_cast<std::size_t>(frame->height));
      // Emulator provides no device timestamp -> host receive selected.
      MSCAL_CHECK(!frame->t_device_ns.has_value());
      MSCAL_CHECK(frame->selected_source == LiveTimestampSource::HostReceive);
      MSCAL_CHECK(frame->selected_ns >= previous_ns);
      previous_ns = frame->selected_ns;
      ++popped;
    }
    MSCAL_CHECK(popped >= 4);
  }

  // --- pixel-format mapping: BGR8 request -> Bgr8 frames (3 bytes/pixel) --
  {
    PylonLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config("camemu://0",
                                          LivePixelFormat::Bgr8)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_frames(2));
    MSCAL_CHECK(src.stop().ok());

    auto frame = src.recording_queue().try_pop();
    MSCAL_CHECK(frame.has_value());
    if (frame) {
      MSCAL_CHECK(frame->pixel_format == LivePixelFormat::Bgr8);
      MSCAL_CHECK_EQ(frame->payload->size(),
                    static_cast<std::size_t>(frame->width) *
                        static_cast<std::size_t>(frame->height) * 3);
    }
  }

  // --- preview/recording independence: overflow on a tiny queue ----------
  {
    PylonLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config("camemu://0", LivePixelFormat::Gray8,
                                          /*queue_capacity=*/2)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_frames(12));
    MSCAL_CHECK(src.stop().ok());

    const auto stats = src.stats();
    MSCAL_CHECK(stats.received_from_backend >= 12);
    MSCAL_CHECK(stats.preview_published >= 12);
    MSCAL_CHECK(stats.recording_rejected_overflow > 0);
    MSCAL_CHECK(stats.recording_accepted <= 2 + 1);  // bounded queue capacity
  }

  // --- keystone: pylon grab -> CameraRecordingSession -> image_folder ----
  {
    const fs::path dir = fresh_dir("replay");
    PylonLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config("camemu://0")).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path recording_dir = dir / "camera" / "recording";
    CameraRecordingSession rec{CameraRecordingConfig{recording_dir}};
    MSCAL_CHECK(rec.start(src).ok());

    MSCAL_CHECK(src.wait_for_frames(5));
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK(rec.state() == CameraRecordingState::Finalized);
    MSCAL_CHECK(rec.stats().final_image_count >= 1);

    CameraAdapterRegistry registry;
    register_camera_image_folder_adapter(registry);
    CameraDataSourceConfig cfg;
    cfg.input_path       = rec.images_dir().string();
    cfg.requested_format = "image_folder";
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = rec.sidecar_path().string();
    cfg.sensor_id        = "cam0";

    auto loaded = load_camera_dataset(registry, cfg);
    MSCAL_CHECK(static_cast<bool>(loaded));
    if (loaded) {
      MSCAL_CHECK_EQ(loaded.value().frames.size(),
                    static_cast<std::size_t>(rec.stats().final_image_count));
    }
  }

  MSCAL_TEST_REPORT("test_pylon_live_camera_source");
}

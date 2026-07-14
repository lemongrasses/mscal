// M8f: OpenCvLiveCameraSource lifecycle, EOF handling, and the keystone
// replay path (OpenCV VideoCapture image-sequence -> M8c
// CameraRecordingSession -> EXISTING image_folder adapter). No physical
// camera is used or required: automated coverage drives cv::VideoCapture
// against a tiny deterministic PNG sequence generated at test runtime
// through OpenCV's imgcodecs-backed CAP_IMAGES reader (no ffmpeg/gstreamer
// dependency), exactly like a bounded, finite video-file source.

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
#include "mscal/sources/live_common/live_camera_source.hpp"
#include "mscal/sources/live_opencv/opencv_live_camera_source.hpp"
#include "mscal/sources/live_recording/camera_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::adapters::camera_image_folder::register_camera_image_folder_adapter;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::load_camera_dataset;
using mscal::sources::live_opencv::OpenCvLiveCameraSource;
using mscal::sources::live_recording::CameraRecordingConfig;
using mscal::sources::live_recording::CameraRecordingSession;
using mscal::sources::live_recording::CameraRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8f_opencv_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

// Writes `count` tiny BGR PNG frames (each a distinct flat color so pixel
// bytes are checkable after a round trip) and returns an OpenCV
// image-sequence pattern path OpenCV opens via CAP_IMAGES -- no video
// codec, no ffmpeg/gstreamer.
std::string write_png_sequence(const fs::path& dir, int count, int width,
                               int height) {
  fs::create_directories(dir);
  for (int i = 0; i < count; ++i) {
    cv::Mat m(height, width, CV_8UC3,
              cv::Scalar(static_cast<double>(i * 5 % 256),
                        static_cast<double>((i * 7 + 1) % 256),
                        static_cast<double>((i * 11 + 2) % 256)));
    cv::imwrite((dir / ("frame_" + std::to_string(i) + ".png")).string(), m);
  }
  return (dir / "frame_%d.png").string();
}

LiveCameraSourceConfig base_config(const std::string& device,
                                  std::size_t queue_capacity = 64) {
  LiveCameraSourceConfig cfg;
  cfg.sensor_id                = "cam0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

}  // namespace

int main() {
  // --- lifecycle: configure -> open -> start -> (EOF) -> stop -> reset ---
  {
    const fs::path dir     = fresh_dir("lifecycle");
    const std::string path = write_png_sequence(dir, 5, 8, 6);

    OpenCvLiveCameraSource src;
    MSCAL_CHECK(src.state() == LiveSourceState::Unconfigured);

    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Ready);

    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Capturing);

    MSCAL_CHECK(src.wait_for_production_end());
    // EOF ends production but does not itself change lifecycle state --
    // mirrors FakeLiveCameraSource's finite-script completion.
    MSCAL_CHECK(src.state() == LiveSourceState::Capturing);
    MSCAL_CHECK_EQ(src.stats().received_from_backend,
                  static_cast<std::uint64_t>(5));

    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Stopped);

    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);
  }

  // --- illegal transitions are rejected with structured errors ---
  {
    OpenCvLiveCameraSource src;
    MSCAL_CHECK(!src.open().ok());   // open() before configure()
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    const fs::path dir     = fresh_dir("illegal");
    const std::string path = write_png_sequence(dir, 2, 4, 4);
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(!src.configure(base_config(path)).ok());  // illegal while Capturing
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());          // Capturing -> Stopped
    MSCAL_CHECK(src.reset().ok());         // Stopped -> Configured: legal
    MSCAL_CHECK(!src.reset().ok());        // Configured -> reset(): illegal
  }

  // --- open failure on an invalid source (no matching frames at all) ---
  {
    OpenCvLiveCameraSource src;
    const fs::path dir = fresh_dir("invalid");
    const std::string path =
        (dir / "does_not_exist_%d.png").string();  // no frame_0 written
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    const auto status = src.open();
    MSCAL_CHECK(!status.ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());
  }

  // --- frame dimensions, Bgr8 payload, and monotonic host timestamps ---
  {
    const fs::path dir      = fresh_dir("frames");
    const int      width    = 8;
    const int      height   = 6;
    const int      count    = 6;
    const std::string path  = write_png_sequence(dir, count, width, height);

    OpenCvLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_production_end());

    std::int64_t previous_ns = -1;
    int          popped      = 0;
    for (;;) {
      auto frame = src.recording_queue().try_pop();
      if (!frame.has_value()) break;
      MSCAL_CHECK_EQ(frame->width, width);
      MSCAL_CHECK_EQ(frame->height, height);
      MSCAL_CHECK(frame->pixel_format == LivePixelFormat::Bgr8);
      MSCAL_CHECK(frame->payload != nullptr);
      MSCAL_CHECK_EQ(frame->payload->size(),
                    static_cast<std::size_t>(width) *
                        static_cast<std::size_t>(height) * 3);
      MSCAL_CHECK(!frame->t_device_ns.has_value());  // never claimed
      MSCAL_CHECK(frame->selected_source == LiveTimestampSource::HostReceive);
      MSCAL_CHECK(frame->selected_ns >= previous_ns);
      previous_ns = frame->selected_ns;
      ++popped;
    }
    MSCAL_CHECK_EQ(popped, count);
    (void)src.stop();
  }

  // --- preview/recording independence: overflow on a tiny queue, preview
  //     still sees every produced frame ---
  {
    const fs::path dir     = fresh_dir("overflow");
    const int      count   = 8;
    const std::string path = write_png_sequence(dir, count, 4, 4);

    OpenCvLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config(path, /*queue_capacity=*/2)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_production_end());

    const auto stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, static_cast<std::uint64_t>(count));
    MSCAL_CHECK_EQ(stats.preview_published, static_cast<std::uint64_t>(count));
    MSCAL_CHECK(stats.recording_rejected_overflow > 0);
    MSCAL_CHECK(stats.recording_accepted < static_cast<std::uint64_t>(count));
    (void)src.stop();
  }

  // --- keystone: OpenCV image-sequence -> CameraRecordingSession ->
  //     image_folder adapter (sidecar_csv) round trip ---
  {
    const fs::path dir      = fresh_dir("replay");
    const int      width    = 8;
    const int      height   = 6;
    const int      count    = 5;
    const std::string path  = write_png_sequence(dir / "src", count, width,
                                                 height);

    OpenCvLiveCameraSource src;
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path recording_dir = dir / "camera" / "recording";
    CameraRecordingSession rec{CameraRecordingConfig{recording_dir}};
    MSCAL_CHECK(rec.start(src).ok());

    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK(rec.state() == CameraRecordingState::Finalized);
    MSCAL_CHECK_EQ(rec.stats().final_image_count,
                  static_cast<std::uint64_t>(count));

    CameraAdapterRegistry registry;
    register_camera_image_folder_adapter(registry);
    CameraDataSourceConfig cfg;
    cfg.input_path        = rec.images_dir().string();
    cfg.requested_format  = "image_folder";
    cfg.timestamp_source  = "sidecar_csv";
    cfg.timestamp_file    = rec.sidecar_path().string();
    cfg.sensor_id         = "cam0";

    auto loaded = load_camera_dataset(registry, cfg);
    MSCAL_CHECK(static_cast<bool>(loaded));
    if (loaded) {
      MSCAL_CHECK_EQ(loaded.value().frames.size(),
                    static_cast<std::size_t>(count));
    }
  }

  MSCAL_TEST_REPORT("test_opencv_live_camera_source");
}

// M8g: SerialLiveImuSource lifecycle, malformed-line handling, and the
// keystone replay path (fixture-file capture -> M8d ImuRecordingSession ->
// EXISTING imu_csv adapter). No real serial hardware is used or required:
// automated coverage drives the backend against a deterministic
// newline-delimited CSV fixture file -- the same wire grammar a real
// serial device would send, replayed from disk exactly like
// OpenCvLiveCameraSource's image-sequence fixture stands in for a camera.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include "mscal/adapters/common/imu_adapter_registry.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"
#include "mscal/sources/live_common/live_imu_source.hpp"
#include "mscal/sources/live_recording/imu_recording_session.hpp"
#include "mscal/sources/live_serial_imu/serial_live_imu_source.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::adapters::common::ImuAdapterRegistry;
using mscal::adapters::common::ImuDataSourceConfig;
using mscal::adapters::common::load_imu_dataset;
using mscal::adapters::imu_csv::register_imu_csv_adapter;
using mscal::sources::live_recording::ImuRecordingConfig;
using mscal::sources::live_recording::ImuRecordingSession;
using mscal::sources::live_recording::ImuRecordingState;
using mscal::sources::live_serial_imu::SerialLiveImuSource;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir(const std::string& tag) {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8g_serial_imu_" + tag + "_" +
                      std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

// Writes a deterministic newline-delimited CSV fixture -- the same grammar
// a real serial device would stream -- and returns its path.
std::string write_fixture(const fs::path& dir, const std::string& name,
                          int count, std::int64_t start_ns,
                          std::int64_t step_ns) {
  fs::create_directories(dir);
  const fs::path path = dir / name;
  std::ofstream out{path};
  out << "timestamp_ns,wx,wy,wz,ax,ay,az\n";
  for (int i = 0; i < count; ++i) {
    const std::int64_t t = start_ns + static_cast<std::int64_t>(i) * step_ns;
    out << t << "," << (0.01 + 0.001 * i) << "," << -0.02 << "," << 0.03
        << "," << 0.1 << "," << -0.1 << "," << (9.81 + 0.01 * i) << "\n";
  }
  out.close();
  return path.string();
}

LiveImuSourceConfig base_config(const std::string& device,
                                std::size_t queue_capacity = 256) {
  LiveImuSourceConfig cfg;
  cfg.sensor_id                = "imu0";
  cfg.device                   = device;
  cfg.recording_queue_capacity = queue_capacity;
  return cfg;
}

}  // namespace

int main() {
  // --- lifecycle: configure -> open -> start -> (EOF) -> stop -> reset ----
  {
    const fs::path dir = fresh_dir("lifecycle");
    const std::string path =
        write_fixture(dir, "imu.csv", 5, 1'000'000'000, 5'000'000);

    SerialLiveImuSource src;
    MSCAL_CHECK(src.state() == LiveSourceState::Unconfigured);

    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Ready);

    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Capturing);

    MSCAL_CHECK(src.wait_for_production_end());
    // EOF ends production but does not itself change lifecycle state --
    // mirrors OpenCvLiveCameraSource/FakeLiveImuSource finite completion.
    MSCAL_CHECK(src.state() == LiveSourceState::Capturing);
    MSCAL_CHECK_EQ(src.stats().received_from_backend,
                  static_cast<std::uint64_t>(5));

    MSCAL_CHECK(src.stop().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Stopped);

    MSCAL_CHECK(src.reset().ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Configured);
  }

  // --- illegal transitions are rejected with structured errors -----------
  {
    SerialLiveImuSource src;
    MSCAL_CHECK(!src.open().ok());   // open() before configure()
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    const fs::path dir = fresh_dir("illegal");
    const std::string path =
        write_fixture(dir, "imu.csv", 2, 0, 5'000'000);
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(!src.start().ok());  // start() before open()

    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(!src.configure(base_config(path)).ok());  // illegal while Capturing
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.stop().ok());     // Capturing -> Stopped
    MSCAL_CHECK(src.reset().ok());    // Stopped -> Configured: legal
    MSCAL_CHECK(!src.reset().ok());   // Configured -> reset(): illegal
  }

  // --- open failure on an invalid source (no such path at all) -----------
  {
    SerialLiveImuSource src;
    const fs::path dir  = fresh_dir("invalid");
    const std::string path = (dir / "does_not_exist.csv").string();
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    const auto status = src.open();
    MSCAL_CHECK(!status.ok());
    MSCAL_CHECK(src.state() == LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());
  }

  // --- canonical units, device timestamps, monotonic host timestamps -----
  {
    const fs::path dir  = fresh_dir("samples");
    const int      count = 6;
    const std::string path =
        write_fixture(dir, "imu.csv", count, 1'000'000'000, 5'000'000);

    SerialLiveImuSource src;
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_production_end());

    std::int64_t previous_ns = -1;
    int          popped      = 0;
    for (;;) {
      auto sample = src.recording_queue().try_pop();
      if (!sample.has_value()) break;
      MSCAL_CHECK(sample->t_device_ns.has_value());
      MSCAL_CHECK_EQ(*sample->t_device_ns,
                    1'000'000'000 + static_cast<std::int64_t>(popped) * 5'000'000);
      MSCAL_CHECK(sample->selected_source == LiveTimestampSource::Device);
      MSCAL_CHECK(sample->selected_ns >= previous_ns);
      previous_ns = sample->selected_ns;
      MSCAL_CHECK_NEAR(sample->gyro_x_rad_s, 0.01 + 0.001 * popped, 1e-9);
      MSCAL_CHECK_NEAR(sample->accel_z_m_s2, 9.81 + 0.01 * popped, 1e-9);
      ++popped;
    }
    MSCAL_CHECK_EQ(popped, count);
    (void)src.stop();
  }

  // --- malformed lines are counted and skipped, not fatal -----------------
  {
    const fs::path dir  = fresh_dir("malformed");
    const fs::path path = dir / "imu.csv";
    fs::create_directories(dir);
    {
      std::ofstream out{path};
      out << "timestamp_ns,wx,wy,wz,ax,ay,az\n";
      out << "1000000000,0.01,-0.02,0.03,0.1,-0.1,9.81\n";
      out << "not,a,valid,numeric,row,here,x\n";        // malformed
      out << "1005000000,0.02,-0.02,0.03,0.1,-0.1,9.81\n";
      out << "\n";                                       // blank, ignored
      out << "# a comment line\n";                        // comment, ignored
      out << "1010000000,0.03,-0.02,0.03,0.1,-0.1,9.81\n";
    }

    SerialLiveImuSource src;
    MSCAL_CHECK(src.configure(base_config(path.string())).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_production_end());

    const auto stats = src.stats();
    MSCAL_CHECK_EQ(stats.received_from_backend, static_cast<std::uint64_t>(3));
    MSCAL_CHECK_EQ(stats.recording_rejected_invalid,
                  static_cast<std::uint64_t>(1));
    (void)src.stop();
  }

  // --- bad header (missing required columns) is a structured Error -------
  {
    const fs::path dir  = fresh_dir("bad_header");
    const fs::path path = dir / "imu.csv";
    fs::create_directories(dir);
    {
      std::ofstream out{path};
      out << "timestamp_ns,wx,wy\n";  // missing wz/ax/ay/az
      out << "1000000000,0.01,-0.02\n";
    }

    SerialLiveImuSource src;
    MSCAL_CHECK(src.configure(base_config(path.string())).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());
    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(src.state() == LiveSourceState::Error);
    MSCAL_CHECK(!src.last_error().empty());
  }

  // --- preview/recording independence: overflow on a tiny queue, preview
  //     still sees every produced sample --------------------------------
  {
    const fs::path dir   = fresh_dir("overflow");
    const int      count = 8;
    const std::string path =
        write_fixture(dir, "imu.csv", count, 0, 5'000'000);

    SerialLiveImuSource src;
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

  // --- keystone: fixture-file capture -> ImuRecordingSession -> EXISTING
  //     imu_csv adapter round trip ------------------------------------
  {
    const fs::path dir   = fresh_dir("replay");
    const int      count = 5;
    const std::string path =
        write_fixture(dir / "src", "device_stream.csv", count,
                     2'000'000'000, 5'000'000);

    SerialLiveImuSource src;
    MSCAL_CHECK(src.configure(base_config(path)).ok());
    MSCAL_CHECK(src.open().ok());
    MSCAL_CHECK(src.start().ok());

    const fs::path recording_dir = dir / "imu" / "recording";
    ImuRecordingSession rec{ImuRecordingConfig{recording_dir}};
    MSCAL_CHECK(rec.start(src).ok());

    MSCAL_CHECK(src.wait_for_production_end());
    MSCAL_CHECK(rec.stop_and_finalize().ok());
    MSCAL_CHECK(rec.state() == ImuRecordingState::Finalized);
    MSCAL_CHECK_EQ(rec.stats().final_row_count,
                  static_cast<std::uint64_t>(count));

    ImuAdapterRegistry registry;
    register_imu_csv_adapter(registry);
    ImuDataSourceConfig cfg;
    cfg.input_path       = rec.csv_path().string();
    cfg.requested_format = "csv";
    cfg.sensor_id        = "imu0";

    auto loaded = load_imu_dataset(registry, cfg);
    MSCAL_CHECK(static_cast<bool>(loaded));
    if (loaded) {
      MSCAL_CHECK_EQ(loaded.value().dataset.samples.size(),
                    static_cast<std::size_t>(count));
    }
  }

  MSCAL_TEST_REPORT("test_serial_live_imu_source");
}

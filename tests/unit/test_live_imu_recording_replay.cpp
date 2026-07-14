// M8d keystone replay E2E: FakeLiveImuSource → IMU recording pipeline →
// finalized imu.csv → EXISTING imu_csv adapter → raw six-axis dataset. No
// custom replay adapter anywhere.

#include "check_macros.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <utility>

#include <unistd.h>

#include "mscal/adapters/common/imu_data_source_config.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/adapters/common/imu_diagnostics_builder.hpp"
#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"
#include "mscal/sources/live_fakes/fake_live_imu_source.hpp"
#include "mscal/sources/live_recording/imu_recording_session.hpp"

namespace fs = std::filesystem;
using namespace mscal::sources::live_common;
using mscal::adapters::common::build_imu_diagnostics;
using mscal::adapters::common::ImuAdapterRegistry;
using mscal::adapters::common::ImuDataSourceConfig;
using mscal::adapters::common::load_imu_dataset;
using mscal::adapters::imu_csv::register_imu_csv_adapter;
using mscal::sources::live_fakes::FakeLiveImuScript;
using mscal::sources::live_fakes::FakeLiveImuSource;
using mscal::sources::live_recording::ImuRecordingConfig;
using mscal::sources::live_recording::ImuRecordingSession;
using mscal::sources::live_recording::ImuRecordingState;

namespace {

int g_dir_counter = 0;

fs::path fresh_dir() {
  const fs::path p = fs::temp_directory_path() /
                     ("mscal_m8d_replay_" + std::to_string(::getpid()) + "_" +
                      std::to_string(g_dir_counter++));
  fs::remove_all(p);
  return p / "imu" / "recording";
}

// Records `script` to a fresh workspace and finalizes; returns the csv path
// through the out-param.
bool record(FakeLiveImuScript script, std::size_t queue_capacity,
            fs::path* csv_path) {
  FakeLiveImuSource src{std::move(script)};
  LiveImuSourceConfig cfg;
  cfg.sensor_id                = "imu0";
  cfg.recording_queue_capacity = queue_capacity;
  if (!src.configure(cfg).ok() || !src.open().ok() || !src.start().ok()) {
    return false;
  }
  ImuRecordingSession rec{ImuRecordingConfig{fresh_dir()}};
  if (!rec.start(src).ok()) return false;
  src.allow_all();
  if (!src.wait_for_production_end()) return false;
  if (!rec.stop_and_finalize().ok()) return false;
  if (rec.state() != ImuRecordingState::Finalized) return false;
  *csv_path = rec.csv_path();
  return true;
}

}  // namespace

int main() {
  // --- keystone: recording read back by the existing imu_csv adapter ------
  {
    FakeLiveImuScript script;
    script.sample_count               = 6;
    script.first_device_timestamp_ns  = 1'000'000'000;
    script.sample_interval_ns         = 5'000'000;  // 200 Hz
    script.gyro_step                  = {0.001, 0.0, 0.0};
    script.accel_step                 = {0.01, 0.0, 0.0};
    script.capabilities.has_device_timestamps = true;

    fs::path csv_path;
    MSCAL_CHECK(record(script, 64, &csv_path));

    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);

    ImuDataSourceConfig cfg;
    cfg.input_path       = csv_path;
    cfg.sensor_id        = "imu0";
    cfg.requested_format = "csv";

    auto loaded = load_imu_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    const auto& ds = loaded.value();

    // Expected sample count and stable (capture) order.
    MSCAL_CHECK_EQ(ds.dataset.samples.size(), std::size_t{6});
    MSCAL_CHECK(ds.metadata.adapter_name == "csv");
    MSCAL_CHECK(ds.metadata.timestamp_unit_inferred == "ns");
    for (std::size_t i = 0; i < ds.dataset.samples.size(); ++i) {
      const auto& s = ds.dataset.samples[i];
      const std::int64_t expected_ns =
          1'000'000'000 + static_cast<std::int64_t>(i) * 5'000'000;
      MSCAL_CHECK_EQ(s.t.nanoseconds(), expected_ns);
      // Deterministic linear ramp, exact through the %.17g round trip.
      MSCAL_CHECK_NEAR(s.gyro_rad_s.x(), 0.001 + static_cast<double>(i) * 0.001,
                       1e-15);
      MSCAL_CHECK_NEAR(s.gyro_rad_s.y(), -0.002, 1e-15);
      MSCAL_CHECK_NEAR(s.gyro_rad_s.z(), 0.003, 1e-15);
      MSCAL_CHECK_NEAR(s.accel_m_s2.x(), 0.05 + static_cast<double>(i) * 0.01,
                       1e-15);
      MSCAL_CHECK_NEAR(s.accel_m_s2.y(), -0.05, 1e-15);
      MSCAL_CHECK_NEAR(s.accel_m_s2.z(), 9.81, 1e-15);
    }

    // Dataset inspection via the existing diagnostics builder.
    const auto diag = build_imu_diagnostics(ds.dataset, ds.metadata);
    MSCAL_CHECK_EQ(diag.sample_count, std::int64_t{6});
    MSCAL_CHECK(diag.timestamp_monotonic);
    MSCAL_CHECK_EQ(diag.duplicate_timestamp_count, std::int64_t{0});
    MSCAL_CHECK_NEAR(diag.sample_rate_hz, 200.0, 0.5);
  }

  // --- repaired timestamps stay monotonic for the adapter ------------------
  {
    FakeLiveImuScript script;
    script.sample_count               = 4;
    script.first_device_timestamp_ns  = 1000;
    script.sample_interval_ns         = 100;
    script.device_timestamp_overrides = {{2, 900}};  // regression -> repair
    script.capabilities.has_device_timestamps = true;

    fs::path csv_path;
    MSCAL_CHECK(record(script, 64, &csv_path));

    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    ImuDataSourceConfig cfg;
    cfg.input_path       = csv_path;
    cfg.sensor_id        = "imu0";
    cfg.requested_format = "csv";
    auto loaded = load_imu_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());  // adapter enforces monotonicity -- repair held
    MSCAL_CHECK_EQ(loaded.value().dataset.samples[2].t.nanoseconds(),
                   std::int64_t{1200});
  }

  // --- host-only timestamp policy (no device timestamps) round-trips ------
  {
    FakeLiveImuScript script;
    script.sample_count              = 3;
    script.provide_device_timestamps = false;
    script.first_host_receive_ns     = 500;
    script.host_receive_interval_ns  = 10;

    fs::path csv_path;
    MSCAL_CHECK(record(script, 64, &csv_path));

    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    ImuDataSourceConfig cfg;
    cfg.input_path       = csv_path;
    cfg.sensor_id        = "imu0";
    cfg.requested_format = "csv";
    auto loaded = load_imu_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().dataset.samples.size(), std::size_t{3});
    for (std::size_t i = 0; i < 3; ++i) {
      MSCAL_CHECK_EQ(loaded.value().dataset.samples[i].t.nanoseconds(),
                     std::int64_t{500 + static_cast<std::int64_t>(i) * 10});
    }
  }

  MSCAL_TEST_REPORT("unit_live_imu_recording_replay");
}

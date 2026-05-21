// Unit tests for the M1b IMU dataset adapter abstraction:
//   - ImuAdapterRegistry resolution (explicit, auto, unsupported, missing
//     adapter list).
//   - build_imu_diagnostics() produces the same numbers as the legacy CSV
//     load path on the same input.
//   - parse_time_unit_label / time_unit_label round-trip.

#include "check_macros.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "mscal/adapters/common/imu_adapter_metadata.hpp"
#include "mscal/adapters/common/imu_adapter_registry.hpp"
#include "mscal/adapters/common/imu_data_source_config.hpp"
#include "mscal/adapters/common/imu_dataset.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/adapters/common/imu_diagnostics_builder.hpp"
#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"

using mscal::ErrorCode;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::TimeUnit;
using mscal::adapters::common::ImuAdapterMetadata;
using mscal::adapters::common::ImuAdapterRegistry;
using mscal::adapters::common::ImuDataSourceConfig;
using mscal::adapters::common::ImuDatasetLoad;
using mscal::adapters::common::IImuDatasetReader;
using mscal::adapters::imu_csv::ImuCsvOptions;
using mscal::adapters::imu_csv::ImuCsvReader;
using mscal::adapters::imu_csv::register_imu_csv_adapter;
using mscal::adapters::imu_csv::sniff_imu_csv;

namespace {

std::string fixture_csv_text() {
  return
    "t,wx,wy,wz,ax,ay,az\n"
    "0.000,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.005,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.010,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.015,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.020,0.0,0.0,0.0,0.0,0.0,9.81\n";
}

std::string write_temp_csv(const std::string& body, const char* name) {
  const auto path = std::filesystem::temp_directory_path() /
                    (std::string{"mscal_adapter_test_"} + name);
  std::ofstream f{path};
  f << body;
  f.close();
  return path.string();
}

std::string write_temp_blob(const std::string& body, const char* name) {
  const auto path = std::filesystem::temp_directory_path() /
                    (std::string{"mscal_adapter_test_"} + name);
  std::ofstream f{path, std::ios::binary};
  f.write(body.data(),
          static_cast<std::streamsize>(body.size()));
  f.close();
  return path.string();
}

SensorId imu0() { return SensorId{SensorKind::Imu, "imu0"}; }

bool contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

}  // namespace

int main() {
  // ---- time-unit label round-trip ------------------------------------------
  {
    using mscal::adapters::common::parse_time_unit_label;
    using mscal::adapters::common::time_unit_label;
    MSCAL_CHECK_EQ(parse_time_unit_label("ns"), TimeUnit::Nanoseconds);
    MSCAL_CHECK_EQ(parse_time_unit_label("us"), TimeUnit::Microseconds);
    MSCAL_CHECK_EQ(parse_time_unit_label("ms"), TimeUnit::Milliseconds);
    MSCAL_CHECK_EQ(parse_time_unit_label("s"),  TimeUnit::Seconds);
    MSCAL_CHECK_EQ(parse_time_unit_label("Nanoseconds"), TimeUnit::Nanoseconds);
    MSCAL_CHECK_EQ(parse_time_unit_label(""),   TimeUnit::Seconds);
    MSCAL_CHECK(time_unit_label(TimeUnit::Seconds) == std::string{"s"});
    MSCAL_CHECK(time_unit_label(TimeUnit::Nanoseconds) == std::string{"ns"});
  }

  // ---- Registry resolution -------------------------------------------------
  {
    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);

    const auto supported = reg.supported_formats();
    MSCAL_CHECK(contains(supported, std::string{"auto"}));
    MSCAL_CHECK(contains(supported, std::string{"csv"}));
    MSCAL_CHECK(reg.has_adapter("csv"));
    MSCAL_CHECK(!reg.has_adapter("rosbag1"));

    // requested_format = "csv" → picks the CSV adapter.
    const std::string path = write_temp_csv(fixture_csv_text(), "explicit.csv");
    ImuDataSourceConfig cfg;
    cfg.input_path        = path;
    cfg.sensor_id         = "imu0";
    cfg.requested_format  = "csv";
    auto reader = reg.create_reader(cfg);
    MSCAL_CHECK(reader.ok());
    MSCAL_CHECK(reader.value() != nullptr);

    // requested_format = "auto" → picks CSV via sniff.
    cfg.requested_format = "auto";
    auto reader2 = reg.create_reader(cfg);
    MSCAL_CHECK(reader2.ok());

    // requested_format = "" defaults to auto.
    cfg.requested_format = "";
    auto reader3 = reg.create_reader(cfg);
    MSCAL_CHECK(reader3.ok());

    // requested_format = "rosbag1" → fails with InvalidArgument and
    // message listing supported formats.
    cfg.requested_format = "rosbag1";
    auto bad = reg.create_reader(cfg);
    MSCAL_CHECK(!bad.ok());
    MSCAL_CHECK_EQ(bad.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(bad.error().message().find("csv") != std::string::npos);
    MSCAL_CHECK(bad.error().message().find("auto") != std::string::npos);

    // Empty registry returns a clean error for auto.
    ImuAdapterRegistry empty;
    cfg.requested_format = "auto";
    auto none = empty.create_reader(cfg);
    MSCAL_CHECK(!none.ok());
    MSCAL_CHECK_EQ(none.code(), ErrorCode::InvalidArgument);
    std::filesystem::remove(path);
  }

  // ---- Auto-detect on a non-CSV file --------------------------------------
  {
    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    const std::string path = write_temp_blob(
        "\x00\x01\x02\x03binary-bag-not-a-csv\n", "fake.bag");
    ImuDataSourceConfig cfg;
    cfg.input_path       = path;
    cfg.sensor_id        = "imu0";
    cfg.requested_format = "auto";
    auto r = reg.create_reader(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("could not auto-detect") != std::string::npos);
    std::filesystem::remove(path);
  }

  // ---- load_imu_dataset: success path through the registry ----------------
  {
    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    const std::string path = write_temp_csv(fixture_csv_text(), "happy.csv");
    ImuDataSourceConfig cfg;
    cfg.input_path        = path;
    cfg.sensor_id         = "imu0";
    cfg.requested_format  = "auto";
    auto loaded = mscal::adapters::common::load_imu_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().dataset.samples.size(),
                   static_cast<std::size_t>(5));
    MSCAL_CHECK(loaded.value().metadata.adapter_name == std::string{"csv"});
    MSCAL_CHECK(loaded.value().metadata.timestamp_unit_inferred == std::string{"s"});

    auto diag = mscal::adapters::common::build_imu_diagnostics(
        loaded.value().dataset, loaded.value().metadata);
    MSCAL_CHECK_EQ(diag.sample_count, static_cast<long long>(5));
    MSCAL_CHECK_NEAR(diag.median_dt_s, 0.005, 1e-9);
    MSCAL_CHECK_NEAR(diag.sample_rate_hz, 200.0, 1e-6);
    MSCAL_CHECK_EQ(diag.inferred_time_unit, TimeUnit::Seconds);
    MSCAL_CHECK(diag.timestamp_monotonic);
    MSCAL_CHECK(diag.input_path == path);
    std::filesystem::remove(path);
  }

  // ---- load_imu_dataset: missing file → DatasetError ----------------------
  {
    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    ImuDataSourceConfig cfg;
    cfg.input_path        = "/nonexistent/path/no_such_imu.csv";
    cfg.sensor_id         = "imu0";
    cfg.requested_format  = "auto";
    auto r = mscal::adapters::common::load_imu_dataset(reg, cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
  }

  // ---- load_imu_dataset: unsupported format → InvalidArgument -------------
  {
    ImuAdapterRegistry reg;
    register_imu_csv_adapter(reg);
    const std::string path = write_temp_csv(fixture_csv_text(), "unsupp.csv");
    ImuDataSourceConfig cfg;
    cfg.input_path        = path;
    cfg.sensor_id         = "imu0";
    cfg.requested_format  = "rosbag2";
    auto r = mscal::adapters::common::load_imu_dataset(reg, cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("rosbag2") != std::string::npos);
    std::filesystem::remove(path);
  }

  // ---- build_imu_diagnostics matches legacy load_imu_csv numbers ----------
  {
    const std::string body =
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0.0001,-0.0002,0.0003,0.01,-0.02,9.80\n"
        "0.005,0.0002,-0.0001,0.0002,0.00,-0.01,9.81\n"
        "0.010,0.0000,0.0000,0.0001,0.01,0.00,9.81\n"
        "0.015,-0.0001,0.0001,0.0000,-0.01,0.01,9.82\n"
        "0.020,0.0001,0.0002,-0.0001,0.00,0.00,9.81\n";
    auto legacy = mscal::adapters::imu_csv::load_imu_csv_from_string(
        body, "match.csv", imu0());
    MSCAL_CHECK(legacy.ok());
    auto loaded =
        mscal::adapters::imu_csv::load_imu_csv_dataset_from_string(
            body, "match.csv", imu0());
    MSCAL_CHECK(loaded.ok());
    auto diag = mscal::adapters::common::build_imu_diagnostics(
        loaded.value().dataset, loaded.value().metadata);
    MSCAL_CHECK_EQ(diag.sample_count, legacy.value().diagnostics.sample_count);
    MSCAL_CHECK_NEAR(diag.duration_s,
                     legacy.value().diagnostics.duration_s, 1e-12);
    MSCAL_CHECK_NEAR(diag.median_dt_s,
                     legacy.value().diagnostics.median_dt_s, 1e-12);
    MSCAL_CHECK_NEAR(diag.sample_rate_hz,
                     legacy.value().diagnostics.sample_rate_hz, 1e-9);
    MSCAL_CHECK_NEAR(diag.accel_norm_mean,
                     legacy.value().diagnostics.accel_norm_mean, 1e-9);
    MSCAL_CHECK_NEAR(diag.gyro_norm_max,
                     legacy.value().diagnostics.gyro_norm_max, 1e-9);
  }

  // ---- ImuCsvReader::read directly (bypassing registry) -------------------
  {
    const std::string path = write_temp_csv(fixture_csv_text(), "direct.csv");
    ImuCsvReader reader;
    ImuDataSourceConfig cfg;
    cfg.input_path = path;
    cfg.sensor_id  = "imu0";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().dataset.samples.size(),
                   static_cast<std::size_t>(5));
    MSCAL_CHECK(r.value().metadata.adapter_name == std::string{"csv"});
    MSCAL_CHECK(r.value().dataset.sensor_id.id() == std::string{"imu0"});
    std::filesystem::remove(path);
  }

  // ---- ImuCsvReader respects ImuDataSourceConfig.timestamp_unit_override --
  {
    const std::string body =
        "t,wx,wy,wz,ax,ay,az\n"
        "0,0,0,0,0,0,9.81\n"
        "5000,0,0,0,0,0,9.81\n"
        "10000,0,0,0,0,0,9.81\n";
    const std::string path = write_temp_csv(body, "override.csv");
    ImuCsvReader reader;
    ImuDataSourceConfig cfg;
    cfg.input_path               = path;
    cfg.sensor_id                = "imu0";
    cfg.timestamp_unit_override  = std::string{"us"};
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(r.value().metadata.timestamp_unit_inferred ==
                std::string{"us"});
    std::filesystem::remove(path);
  }

  // ---- sniffer: positive and negative cases --------------------------------
  {
    const std::string csv_path =
        write_temp_csv(fixture_csv_text(), "sniff.csv");
    MSCAL_CHECK(sniff_imu_csv(csv_path));
    std::filesystem::remove(csv_path);

    const std::string blob_path =
        write_temp_blob("not even close to csv\n", "sniff.bag");
    MSCAL_CHECK(!sniff_imu_csv(blob_path));
    std::filesystem::remove(blob_path);

    MSCAL_CHECK(!sniff_imu_csv("/nonexistent/path/x.csv"));
  }

  MSCAL_TEST_REPORT("adapter_common");
}

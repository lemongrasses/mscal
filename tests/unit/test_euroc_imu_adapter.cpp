// Unit tests for adapters/euroc_imu (M5al).

#include "check_macros.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/adapters/common/imu_adapter_registry.hpp"
#include "mscal/adapters/common/imu_data_source_config.hpp"
#include "mscal/adapters/common/imu_diagnostics_builder.hpp"
#include "mscal/adapters/common/imu_dataset_reader.hpp"
#include "mscal/adapters/euroc_imu/euroc_imu_reader.hpp"
#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::ErrorCode;
using mscal::SensorKind;
using mscal::adapters::common::ImuAdapterRegistry;
using mscal::adapters::common::ImuDataSourceConfig;
using mscal::adapters::common::build_imu_diagnostics;
using mscal::adapters::common::load_imu_dataset;
using mscal::adapters::euroc_imu::EurocImuReader;
using mscal::adapters::euroc_imu::register_euroc_imu_adapter;
using mscal::adapters::euroc_imu::sniff_euroc_imu;
using mscal::adapters::imu_csv::register_imu_csv_adapter;
using mscal::adapters::imu_csv::sniff_imu_csv;

namespace fs = std::filesystem;

namespace {

constexpr const char* kFixtureDir =
    "tests/fixtures/euroc/euroc_imu_minimal/mav0/imu0";
constexpr const char* kGenericCsv =
    "tests/fixtures/imu/simple_static_imu.csv";

fs::path repo_root() {
  return fs::absolute(fs::path{__FILE__}.parent_path() / ".." / "..");
}

fs::path fixture_dir() { return repo_root() / kFixtureDir; }
fs::path fixture_csv() { return fixture_dir() / "data.csv"; }
fs::path generic_csv() { return repo_root() / kGenericCsv; }

fs::path make_temp_dir(const char* suffix) {
  const auto base = fs::temp_directory_path() /
                    (std::string{"mscal_euroc_imu_"} + suffix);
  std::error_code ec;
  fs::create_directories(base, ec);
  return base;
}

void write_text(const fs::path& p, const std::string& body) {
  std::ofstream f{p};
  f << body;
}

ImuDataSourceConfig cfg_for(const fs::path& path, const char* fmt = "auto") {
  ImuDataSourceConfig cfg;
  cfg.input_path       = path;
  cfg.sensor_id        = "imu0";
  cfg.requested_format = fmt;
  return cfg;
}

const char* kEurocHeader =
    "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],"
    "w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],"
    "a_RS_S_z [m s^-2]\n";

void setup_minimal_imu_dir(const fs::path& imu_dir) {
  write_text(imu_dir / "data.csv",
             std::string{kEurocHeader} +
                 "1000,0.1,-0.2,0.3,0.01,-0.02,9.81\n"
                 "2000,0.2,-0.1,0.2,0.00,-0.01,9.80\n"
                 "3000,0.1,-0.2,0.3,0.01,-0.02,9.81\n");
}

}  // namespace

int main() {
  EurocImuReader reader;
  const fs::path fixture = fixture_dir();
  const fs::path csv     = fixture_csv();

  MSCAL_CHECK_EQ(reader.format_name(), "euroc_imu");

  MSCAL_CHECK(sniff_euroc_imu(fixture));
  MSCAL_CHECK(sniff_euroc_imu(csv));
  MSCAL_CHECK(!sniff_euroc_imu(generic_csv()));

  {
    auto loaded = reader.read(cfg_for(fixture, "euroc_imu"));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().dataset.samples.size(), std::size_t{10});
    MSCAL_CHECK_EQ(loaded.value().dataset.samples[0].t.nanoseconds(),
                   1000000000LL);
    MSCAL_CHECK_NEAR(loaded.value().dataset.samples[0].gyro_rad_s.x(), 0.0001,
                     1e-12);
    MSCAL_CHECK_NEAR(loaded.value().dataset.samples[0].accel_m_s2.z(), 9.80,
                     1e-9);
    MSCAL_CHECK_EQ(loaded.value().metadata.adapter_name, "euroc_imu");
    MSCAL_CHECK_EQ(loaded.value().metadata.timestamp_unit_inferred, "ns");

    const auto diag = build_imu_diagnostics(loaded.value().dataset,
                                            loaded.value().metadata);
    MSCAL_CHECK(diag.timestamp_monotonic);
    MSCAL_CHECK_NEAR(diag.sample_rate_hz, 200.0, 1.0);
    MSCAL_CHECK(diag.median_dt_s > 0.0);
  }

  {
    auto loaded = reader.read(cfg_for(csv, "euroc_imu"));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().dataset.samples.size(), std::size_t{10});
  }

  {
    const auto dir = make_temp_dir("no_gyro");
    setup_minimal_imu_dir(dir);
    write_text(dir / "data.csv",
               "#timestamp [ns],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
               "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
               "1000,0,0,0,0,0\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ImuCsvHeaderInvalid);
    fs::remove_all(dir);
  }

  {
    const auto dir = make_temp_dir("no_accel");
    write_text(dir / "data.csv",
               std::string{kEurocHeader} + "1000,0,0,0\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    fs::remove_all(dir);
  }

  {
    const auto dir = make_temp_dir("dup");
    setup_minimal_imu_dir(dir);
    write_text(dir / "data.csv",
               std::string{kEurocHeader} + "1000,0,0,0,0,0,0\n2000,0,0,0,0,0,0\n"
               "2000,0,0,0,0,0,0\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    fs::remove_all(dir);
  }

  {
    const auto dir = make_temp_dir("non_mono");
    setup_minimal_imu_dir(dir);
    write_text(dir / "data.csv",
               std::string{kEurocHeader} +
                   "3000,0,0,0,0,0,0\n1000,0,0,0,0,0,0\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    fs::remove_all(dir);
  }

  {
    const auto dir = make_temp_dir("nan");
    setup_minimal_imu_dir(dir);
    write_text(dir / "data.csv",
               std::string{kEurocHeader} + "1000,nan,0,0,0,0,0\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    fs::remove_all(dir);
  }

  {
    const auto dir = make_temp_dir("header_only");
    write_text(dir / "data.csv", kEurocHeader);
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    fs::remove_all(dir);
  }

  {
    ImuAdapterRegistry reg;
    register_euroc_imu_adapter(reg);
    register_imu_csv_adapter(reg);
    auto loaded = load_imu_dataset(reg, cfg_for(fixture, "auto"));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().metadata.detected_format, "euroc_imu");
  }

  {
    ImuAdapterRegistry reg;
    register_euroc_imu_adapter(reg);
    register_imu_csv_adapter(reg);
    auto loaded = load_imu_dataset(reg, cfg_for(generic_csv(), "auto"));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().metadata.detected_format, "csv");
  }

  return 0;
}

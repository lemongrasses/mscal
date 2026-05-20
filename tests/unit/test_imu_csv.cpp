// IMU CSV adapter: parser, time-unit inference, statistics, error paths.

#include "check_macros.hpp"

#include <cstdint>
#include <cmath>
#include <string>

#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"

using namespace mscal;
using namespace mscal::adapters::imu_csv;

namespace {

SensorId imu0() { return SensorId{SensorKind::Imu, "imu0"}; }

std::string make_seconds_csv() {
  return
    "t,wx,wy,wz,ax,ay,az\n"
    "0.000,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.005,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.010,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.015,0.0,0.0,0.0,0.0,0.0,9.81\n"
    "0.020,0.0,0.0,0.0,0.0,0.0,9.81\n";
}

}  // namespace

int main() {
  // ---- Valid CSV: seconds inferred ----------------------------------------
  {
    auto r = load_imu_csv_from_string(make_seconds_csv(), "ok.csv", imu0());
    MSCAL_CHECK(r.ok());
    const auto& d = r.value().diagnostics;
    MSCAL_CHECK_EQ(d.sample_count, static_cast<long long>(5));
    MSCAL_CHECK_EQ(d.inferred_time_unit, TimeUnit::Seconds);
    MSCAL_CHECK_NEAR(d.duration_s, 0.020, 1e-9);
    MSCAL_CHECK_NEAR(d.median_dt_s, 0.005, 1e-9);
    MSCAL_CHECK_NEAR(d.sample_rate_hz, 200.0, 1e-6);
    MSCAL_CHECK(d.timestamp_monotonic);
    MSCAL_CHECK_EQ(d.duplicate_timestamp_count, static_cast<long long>(0));
    MSCAL_CHECK_EQ(d.non_monotonic_count, static_cast<long long>(0));
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(0));
    MSCAL_CHECK(d.input_path == std::string{"ok.csv"});
    MSCAL_CHECK_EQ(d.sensor_id.kind(), SensorKind::Imu);
    MSCAL_CHECK(d.sensor_id.id() == std::string{"imu0"});

    // Norm stats: all samples have gyro_norm=0, accel_norm=9.81.
    MSCAL_CHECK_NEAR(d.gyro_norm_mean, 0.0, 1e-12);
    MSCAL_CHECK_NEAR(d.accel_norm_min, 9.81, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_max, 9.81, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_mean, 9.81, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_std,  0.0,  1e-9);
  }

  // ---- Empty file ----------------------------------------------------------
  {
    auto r = load_imu_csv_from_string("", "empty.csv", imu0());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ImuCsvHeaderInvalid);
  }

  // ---- Header but no data --------------------------------------------------
  {
    auto r = load_imu_csv_from_string("t,wx,wy,wz,ax,ay,az\n",
                                      "no_rows.csv", imu0());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
  }

  // ---- Missing required column --------------------------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay\n"                  // missing az
        "0.0,0,0,0,0,0\n",
        "missing_az.csv", imu0());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ImuCsvHeaderInvalid);
    MSCAL_CHECK(r.error().message().find("az/accel_z") != std::string::npos);
  }

  // ---- Non-numeric value (line number must appear) ------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,oops,0,0,0,0,9.81\n",
        "bad_row.csv", imu0());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ImuCsvRowInvalid);
    MSCAL_CHECK(r.error().message().find(":3:") != std::string::npos);
    MSCAL_CHECK(r.error().message().find("wx") != std::string::npos);
  }

  // ---- Whitespace + blank lines tolerated ---------------------------------
  {
    auto r = load_imu_csv_from_string(
        "  t , wx , wy , wz , ax , ay , az \n"
        "\n"
        "  0.000 , 0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 9.81 \n"
        "  0.005 , 0.0 , 0.0 , 0.0 , 0.0 , 0.0 , 9.81 \n",
        "ws.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.sample_count, static_cast<long long>(2));
  }

  // ---- Header alias: gyro_x/gyro_y/gyro_z + accel_x/y/z + timestamp -------
  {
    auto r = load_imu_csv_from_string(
        "timestamp,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n",
        "aliases.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.sample_count, static_cast<long long>(2));
  }

  // ---- Time-unit inference -------------------------------------------------
  {
    // Milliseconds: timestamps in the ~1e11..1e14 range.
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "1700000000000,0,0,0,0,0,9.81\n"
        "1700000000005,0,0,0,0,0,9.81\n"
        "1700000000010,0,0,0,0,0,9.81\n",
        "ms.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.inferred_time_unit, TimeUnit::Milliseconds);
    MSCAL_CHECK_NEAR(r.value().diagnostics.duration_s, 0.010, 1e-9);
    MSCAL_CHECK_NEAR(r.value().diagnostics.median_dt_s, 0.005, 1e-9);
  }
  {
    // Microseconds: timestamps in the ~1e14..1e17 range.
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "1700000000000000,0,0,0,0,0,9.81\n"
        "1700000000005000,0,0,0,0,0,9.81\n"
        "1700000000010000,0,0,0,0,0,9.81\n",
        "us.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.inferred_time_unit, TimeUnit::Microseconds);
    MSCAL_CHECK_NEAR(r.value().diagnostics.duration_s, 0.010, 1e-9);
  }
  {
    // Nanoseconds: header label override (works even for small magnitudes).
    auto r = load_imu_csv_from_string(
        "timestamp_ns,wx,wy,wz,ax,ay,az\n"
        "0,0,0,0,0,0,9.81\n"
        "5000000,0,0,0,0,0,9.81\n"
        "10000000,0,0,0,0,0,9.81\n",
        "ns.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.inferred_time_unit, TimeUnit::Nanoseconds);
    MSCAL_CHECK_NEAR(r.value().diagnostics.duration_s, 0.010, 1e-9);
  }
  {
    // Seconds via the time_s header label.
    auto r = load_imu_csv_from_string(
        "time_s,wx,wy,wz,ax,ay,az\n"
        "0.0,0,0,0,0,0,9.81\n"
        "0.01,0,0,0,0,0,9.81\n",
        "time_s.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.inferred_time_unit, TimeUnit::Seconds);
  }

  // ---- Forced unit overrides inference ------------------------------------
  {
    ImuCsvOptions opt;
    opt.force_time_unit = TimeUnit::Microseconds;
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0,0,0,0,0,0,9.81\n"
        "5000,0,0,0,0,0,9.81\n"
        "10000,0,0,0,0,0,9.81\n",
        "forced_us.csv", imu0(), opt);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.inferred_time_unit, TimeUnit::Microseconds);
    MSCAL_CHECK_NEAR(r.value().diagnostics.duration_s, 0.010, 1e-9);
  }

  // ---- Duplicate timestamps -----------------------------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n"   // dup
        "0.010,0,0,0,0,0,9.81\n",
        "dup.csv", imu0());
    MSCAL_CHECK(r.ok());
    const auto& d = r.value().diagnostics;
    MSCAL_CHECK_EQ(d.duplicate_timestamp_count, static_cast<long long>(1));
    MSCAL_CHECK(d.timestamp_monotonic);
    MSCAL_CHECK(d.warnings.size() >= static_cast<std::size_t>(1));
  }

  // ---- Non-monotonic timestamps -------------------------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.010,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n",  // goes backwards
        "nonmono.csv", imu0());
    MSCAL_CHECK(r.ok());
    const auto& d = r.value().diagnostics;
    MSCAL_CHECK(!d.timestamp_monotonic);
    MSCAL_CHECK_EQ(d.non_monotonic_count, static_cast<long long>(1));
  }

  // ---- Gap detection ------------------------------------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n"
        "0.010,0,0,0,0,0,9.81\n"
        "0.015,0,0,0,0,0,9.81\n"
        "0.100,0,0,0,0,0,9.81\n",  // gap: dt = 0.085 vs median 0.005
        "gap.csv", imu0());
    MSCAL_CHECK(r.ok());
    const auto& d = r.value().diagnostics;
    MSCAL_CHECK_NEAR(d.median_dt_s, 0.005, 1e-9);
    MSCAL_CHECK(d.max_gap_s > 0.08);
    MSCAL_CHECK_EQ(d.gap_count, static_cast<long long>(1));
  }

  // ---- Gyro norm and accel norm statistics --------------------------------
  {
    // Use a mix so min/mean/max/std are all distinct.
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,1,0,0,0,0,1\n"            // |g|=1   |a|=1
        "0.005,3,4,0,0,0,2\n"            // |g|=5   |a|=2
        "0.010,0,0,12,0,3,4\n",          // |g|=12  |a|=5
        "norms.csv", imu0());
    MSCAL_CHECK(r.ok());
    const auto& d = r.value().diagnostics;
    MSCAL_CHECK_NEAR(d.gyro_norm_min,  1.0, 1e-9);
    MSCAL_CHECK_NEAR(d.gyro_norm_max, 12.0, 1e-9);
    MSCAL_CHECK_NEAR(d.gyro_norm_mean, (1.0 + 5.0 + 12.0) / 3.0, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_min,  1.0, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_max,  5.0, 1e-9);
    MSCAL_CHECK_NEAR(d.accel_norm_mean, (1.0 + 2.0 + 5.0) / 3.0, 1e-9);
    MSCAL_CHECK(d.gyro_norm_std  > 0.0);
    MSCAL_CHECK(d.accel_norm_std > 0.0);
  }

  // ---- Comment + leading whitespace lines ---------------------------------
  {
    auto r = load_imu_csv_from_string(
        "# Sample fixture\n"
        "t,wx,wy,wz,ax,ay,az\n"
        "# inline comment line\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0,9.81\n",
        "comment.csv", imu0());
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().diagnostics.sample_count, static_cast<long long>(2));
  }

  // ---- Row with too few columns rejected ----------------------------------
  {
    auto r = load_imu_csv_from_string(
        "t,wx,wy,wz,ax,ay,az\n"
        "0.000,0,0,0,0,0,9.81\n"
        "0.005,0,0,0,0,0\n",                   // too short
        "short.csv", imu0());
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::ImuCsvRowInvalid);
    MSCAL_CHECK(r.error().message().find(":3:") != std::string::npos);
  }

  MSCAL_TEST_REPORT("imu_csv");
}

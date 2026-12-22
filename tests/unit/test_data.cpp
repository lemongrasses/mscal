// Dataset readers on small generated folders.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <functional>
#include <optional>
#include <random>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"

namespace mscal::data {
namespace {

class TempDir {
 public:
  TempDir() : path_(fs::temp_directory_path() / ("mscal_data_" + new_id("t"))) { fs::create_directories(path_); }
  ~TempDir() { fs::remove_all(path_); }
  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

void write_text(const fs::path& p, const std::string& s) {
  fs::create_directories(p.parent_path());
  std::ofstream(p) << s;
}

TEST(KittiRaw, StreamsTimestampsAndClouds) {
  TempDir dir;
  const fs::path& d = dir.path();
  const cv::Mat img(8, 12, CV_8U, cv::Scalar(100));
  fs::create_directories(d / "image_00" / "data");
  for (int i = 0; i < 2; ++i) cv::imwrite((d / "image_00" / "data" / ("000000000" + std::to_string(i) + ".png")).string(), img);
  write_text(d / "image_00" / "timestamps.txt", "2011-09-26 15:52:40.087864320\n2011-09-26 15:52:40.295419904\n");
  // Velodyne: one binary and one ASCII scan.
  fs::create_directories(d / "velodyne_points" / "data");
  const float bin[8] = {1.f, 2.f, 3.f, 0.5f, -1.f, 0.f, 0.25f, 0.f};
  std::ofstream(d / "velodyne_points" / "data" / "0000000000.bin", std::ios::binary)
      .write(reinterpret_cast<const char*>(bin), sizeof(bin));
  write_text(d / "velodyne_points" / "data" / "0000000001.txt", "1.5 2.5 -3.5 0.1\n\n4 5 6\n");
  write_text(d / "velodyne_points" / "timestamps.txt", "2011-09-26 15:52:40.343739199\n2011-09-26 15:52:40.447523868\n");
  write_text(d / "oxts" / "data" / "0000000000.txt", "ignored\n");

  auto r = open_reader("auto", d);
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->reader_id(), "kitti_raw");
  const auto streams = r.value()->streams();
  ASSERT_EQ(streams.size(), 2u);  // oxts is not read
  EXPECT_EQ(streams[0].name, "image_00");
  EXPECT_EQ(streams[1].name, "velodyne_points");
  EXPECT_EQ(streams[1].kind, "lidar");

  const auto frames = r.value()->image_frames("image_00").value();
  ASSERT_EQ(frames.size(), 2u);
  // 2011-09-26 15:52:40 UTC = 1317052360 s; fractional part kept to the nanosecond.
  EXPECT_EQ(frames[0].timestamp_ns, 1317052360LL * 1000000000LL + 87864320LL);
  EXPECT_EQ(frames[1].timestamp_ns - frames[0].timestamp_ns, 207555584LL);

  const auto clouds = r.value()->cloud_frames("velodyne_points").value();
  ASSERT_EQ(clouds.size(), 2u);
  EXPECT_FALSE(r.value()->cloud_frames("image_00").ok());
  const auto c0 = read_cloud(clouds[0].path).value();
  ASSERT_EQ(c0.points.size(), 2u);
  EXPECT_FLOAT_EQ(c0.points[1][0], -1.f);
  EXPECT_FLOAT_EQ(c0.points[1][2], 0.25f);
  const auto c1 = read_cloud(clouds[1].path).value();
  ASSERT_EQ(c1.points.size(), 2u);
  EXPECT_FLOAT_EQ(c1.points[0][2], -3.5f);
  EXPECT_FLOAT_EQ(c1.points[1][3], 0.f);  // intensity absent -> 0
  // Every consumed file (incl. timestamps) is fingerprinted.
  EXPECT_EQ(r.value()->files().size(), 6u);
}

// LiDAR/IMU sequence in the ASL layout written by scripts/convert/rosbag1_lidar_imu.py.
TEST(EurocAsl, LidarStreamWithPointTimes) {
  TempDir dir;
  const fs::path m = dir.path() / "mav0";
  write_text(m / "imu0" / "data.csv",
             "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
             "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n1000000000,0.1,0,0,0,0,9.81\n1005000000,0.2,0,0,0,0,9.81\n");
  fs::create_directories(m / "lidar0" / "data");
  const float rec[10] = {1.f, 2.f, 3.f, 7.f, 0.f, 4.f, 5.f, 6.f, 8.f, 0.0995f};
  std::ofstream(m / "lidar0" / "data" / "1000000000.xyzit", std::ios::binary)
      .write(reinterpret_cast<const char*>(rec), sizeof(rec));
  write_text(m / "lidar0" / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.xyzit\n1100000000,missing.xyzit\n");
  write_text(m / "lidar0" / "sensor.yaml", "sensor_type: lidar\nrate_hz: 10\n");

  auto r = open_reader("auto", dir.path());
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  EXPECT_EQ(r.value()->reader_id(), "euroc_asl");
  const auto streams = r.value()->streams();
  ASSERT_EQ(streams.size(), 2u);
  EXPECT_EQ(streams[0].kind, "imu");
  EXPECT_EQ(streams[1].name, "lidar0");
  EXPECT_EQ(streams[1].kind, "lidar");
  EXPECT_EQ(streams[1].count, 1u);
  EXPECT_EQ(streams[1].details["missing_scans"], 1);
  EXPECT_FALSE(r.value()->image_frames("lidar0").ok());
  const auto clouds = r.value()->cloud_frames("lidar0").value();
  ASSERT_EQ(clouds.size(), 1u);
  EXPECT_EQ(clouds[0].timestamp_ns, 1000000000);
  const auto c = read_cloud(clouds[0].path).value();
  ASSERT_EQ(c.points.size(), 2u);
  ASSERT_EQ(c.time_s.size(), 2u);
  EXPECT_FLOAT_EQ(c.points[1][2], 6.f);
  EXPECT_FLOAT_EQ(c.points[1][3], 8.f);
  EXPECT_FLOAT_EQ(c.time_s[1], 0.0995f);
  EXPECT_FALSE(read_cloud(dir.path() / "mav0" / "imu0" / "data.csv").ok());
  // data.csv, sensor.yaml and the scan of lidar0; data.csv of imu0.
  EXPECT_EQ(r.value()->files().size(), 4u);
}

TEST(EurocAsl, ImuOriginKeepsEveryNanosecond) {
  TempDir dir;  // ns timestamps near 1.6e18: a double scale of 1e-9 put the origin ~100 ns off
  write_text(dir.path() / "mav0" / "imu0" / "data.csv",
             "#timestamp [ns],wx,wy,wz,ax,ay,az\n1600000000000000123,0,0,0,0,0,9.81\n1600000000005000123,0,0,0,0,0,9.81\n");
  auto r = open_reader("euroc_asl", dir.path());
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  auto c = r.value()->read_imu("imu0", {-1});
  ASSERT_TRUE(c.ok());
  EXPECT_EQ(c.value().origin_ns, 1600000000000000123LL);
  EXPECT_DOUBLE_EQ(c.value().columns[0][1], 0.005);
}

// KI-11: every other row unusable used to read as a clean recording at half the rate, with no word.
TEST(ImuRows, UnusableRowsAreLeftOutAndCounted) {
  const std::string good = ",0.1,0.2,0.3,0,0,9.81\n";
  const std::vector<std::string> bad = {",nan,0.2,0.3,0,0,9.81\n", ",inf,0.2,0.3,0,0,9.81\n", ",1e999,0.2,0.3,0,0,9.81\n",
                                        ",0.1,abc,0.3,0,0,9.81\n", ",0.1,0.2\n"};
  std::string csv = "#timestamp [ns],wx,wy,wz,ax,ay,az\n\r\n", plain = "t,wx,wy,wz,ax,ay,az\n";
  for (std::size_t i = 0; i < 2 * bad.size(); ++i) {
    const std::string& rest = i % 2 ? bad[i / 2] : good;
    csv += std::to_string(1600000000000000000LL + static_cast<long long>(i) * 5000000) + rest;
    plain += std::to_string(0.005 * static_cast<double>(i)) + rest;
  }
  csv += "nan" + good;  // a time that is not a number, after the first sample: a bad row, not a header
  plain += "nan" + good;
  TempDir dir;
  write_text(dir.path() / "mav0" / "imu0" / "data.csv", csv);
  write_text(dir.path() / "imu.csv", plain);
  for (const auto& [reader, path, stream] : {std::tuple{"euroc_asl", dir.path(), "imu0"}, std::tuple{"imu_csv", dir.path() / "imu.csv", "imu"}}) {
    auto r = open_reader(reader, path);
    ASSERT_TRUE(r.ok()) << r.error().to_string();
    auto c = r.value()->read_imu(stream, {0});
    ASSERT_TRUE(c.ok()) << c.error().to_string();
    EXPECT_EQ(c.value().count, bad.size()) << reader;
    EXPECT_EQ(c.value().unusable_rows, bad.size() + 1) << reader;
    EXPECT_EQ(c.value().gaps, 0u) << reader << ": why the gap count cannot stand in for this";
    EXPECT_EQ(c.value().loss_note(), "6 IMU rows hold no usable sample (missing or non-finite values)") << reader;
    EXPECT_NEAR(c.value().nominal_dt_s, 0.005, 1e-9) << reader << ": the rows left out count as samples";
    EXPECT_NEAR(c.value().dt_mean_s, 0.010, 1e-9) << reader;
    EXPECT_EQ(c.value().missing_samples, 6u) << reader;
  }
}

// What is missing is measured against the interval the sensor sampled at, for the loss patterns of a
// recording (KI-11), and nothing is reported missing where only the receive times are uneven.
TEST(ImuRows, MissingSamplesAreEstimated) {
  struct Case {
    const char* name;
    std::function<bool(int)> keep;  // sample k of 12000 at 200 Hz (60 s)
    bool bursty;                    // receive times: pairs of samples arriving 2 ms and 8 ms apart, at random
    double missing, tolerance;
    std::size_t gaps;
    double stall = 0;               // the first so many seconds of every 0.6 s arrive together, at their end
  };
  std::mt19937 rng(11);
  std::vector<double> u(12000);
  for (auto& v : u) v = std::uniform_real_distribution<double>(0, 1)(rng);
  const auto all = [](int) { return true; };
  const auto lost = [&](double p) { return [&u, p](int k) { return u[static_cast<std::size_t>(k)] >= p; }; };
  const auto pause = [](int k) { return k < 4000 || k >= 4400; };  // 2 s
  const auto often = [](int k) { return k % 120 < 52 || k % 120 >= 68; };  // without 80 ms of every 600 ms: a gap in every second
  const std::vector<Case> cases{{"80 ms of 600 ms", often, false, 16.0 / 120, 0.002, 100},
                                {"80 ms of 600 ms, bursty", often, true, 16.0 / 120, 0.01, 99},
                                {"late by up to 80 ms of 600 ms, bursty", all, true, 0, 0.002, 99, 0.08},
                                {"complete", all, false, 0, 0, 0},          {"complete, bursty", all, true, 0, 0, 0},
                                {"10 % at random", lost(0.1), false, 0.10, 0.01, 0}, {"60 % at random", lost(0.6), false, 0.60, 0.02, 99},
                                {"a 2 s pause", pause, false, 400.0 / 12000, 1e-9, 1}, {"a 2 s pause, bursty", pause, true, 400.0 / 12000, 0.002, 1}};
  for (const auto& c : cases) {
    TempDir dir;
    std::string plain = "t,wx,wy,wz,ax,ay,az\n";
    for (int k = 0; k < 12000; ++k) {
      if (!c.keep(k)) continue;
      double t = 100 + 0.005 * k + (c.bursty ? 0.004 * u[static_cast<std::size_t>(k)] * (k % 3 - 1) : 0.0);
      if (const int phase = k % 120; phase * 0.005 < c.stall) t = 100 + 0.005 * (k - phase) + c.stall + 1e-5 * phase;
      plain += std::to_string(t) + ",0.1,0.2,0.3,0,0,9.81\n";
    }
    write_text(dir.path() / "imu.csv", plain);
    const auto m = open_reader("imu_csv", dir.path() / "imu.csv").value()->read_imu("imu", {}).value();
    EXPECT_NEAR(m.nominal_dt_s, 0.005, c.stall > 0 ? 0.0005 : 0.0001) << c.name;
    EXPECT_NEAR(m.missing_ratio(), c.missing, c.tolerance) << c.name;
    if (c.gaps != 99) EXPECT_EQ(m.long_gaps, c.gaps) << c.name;
    EXPECT_EQ(m.loss_note().empty(), c.missing == 0 && c.stall == 0) << c.name << ": " << m.loss_note();
  }
}

// A recording on host receive time keeps the device's stamps beside it. A sample that came late is there; one that never
// came is not. The patterns are the two that receive times alone still get wrong (docs/evidence/imu_loss.md, "Still
// wrong"), at a rate and with pauses none of the limits was chosen on.
TEST(ImuRows, TheDevicesOwnClockTellsLateFromLost) {
  constexpr std::int64_t kStep = 8'000'000;  // 125 Hz
  constexpr int kN = 5000;                   // 40 s
  std::mt19937 rng(5);
  std::vector<double> u(kN);
  for (auto& v : u) v = std::uniform_real_distribution<double>(0, 1)(rng);
  struct Case {
    const char* name;
    std::function<bool(int)> keep;
    std::function<double(int)> late_ms;
    std::function<std::int64_t(int)> stamp;  // the device's, of sample k
    bool device_clock;
    std::size_t missing;
  };
  const auto all = [](int) { return true; };
  const auto uneven = [&](int k) { return 3 * u[static_cast<std::size_t>(k)]; };
  // Every 3 s the samples wait 0.4 s and are then handed over a little faster than they are made.
  const auto held_back = [&](int k) { return std::max(0.0, 400 - 2.0 * (k % 375)) + uneven(k); };
  const auto runs = [](int k) { return 77'000'000'000 + k * (kStep + 160); };  // 20 ppm off the host's
  const auto half = [](int k) { return k % 125 < 62; };                        // half of every second is lost
  const auto some = [&](int k) { return k == 0 || u[static_cast<std::size_t>(k)] > 0.02; };
  const std::size_t few = static_cast<std::size_t>(std::count_if(u.begin() + 1, u.end() - 1, [](double v) { return v <= 0.02; }));
  const auto frozen = [](int) { return std::int64_t{315964782000000000}; };
  const auto gets_time = [&](int k) { return k < 2000 ? runs(k) : runs(k) + 1'000'000'000; };  // the clock is set, 1 s on
  const auto starts_late = [&](int k) { return k < 2000 ? frozen(k) : runs(k) + frozen(k); };
  const std::vector<Case> cases{{"late", all, held_back, runs, true, 0},
                                {"lost, uneven", half, uneven, runs, true, 63 * 39},
                                {"lost one by one and late", some, held_back, runs, true, few},
                                {"frozen, complete", all, uneven, frozen, false, 0},
                                {"frozen, lost", [](int k) { return k < 1000 || k >= 1250; }, uneven, frozen, false, 250},
                                {"a step of the clock", all, uneven, gets_time, false, 0},
                                {"satellite time in the middle", all, uneven, starts_late, false, 0}};
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    TempDir dir;
    std::string csv = "#timestamp [ns],wx,wy,wz,ax,ay,az\n", stamps = "#written [ns] (data.csv),device [ns] (empty: none reported),host receive [ns] (steady clock)\n";
    std::int64_t last = 0;
    std::size_t kept = 0;
    for (int k = 0; k < kN; ++k) {
      if (!c.keep(k)) continue;
      ++kept;
      const std::int64_t t = std::max(last + 1000, 1'600'000'000'000'000'000 + k * kStep + static_cast<std::int64_t>(1e6 * c.late_ms(k)));
      last = t;
      csv += std::to_string(t) + ",0.1,0.2,0.3,0,0,9.81\n";
      stamps += std::to_string(t) + "," + std::to_string(c.stamp(k)) + "," + std::to_string(t - 1'500'000'000'000'000'000) + "\n";
    }
    write_text(dir.path() / "mav0" / "imu0" / "data.csv", csv);
    write_text(dir.path() / "mav0" / "imu0" / "device_stamps.csv", stamps);
    const auto m = open_reader("euroc_asl", dir.path()).value()->read_imu("imu0", {0}).value();
    EXPECT_EQ(m.count, kept);
    EXPECT_EQ(m.device_clock, c.device_clock);
    if (c.device_clock) EXPECT_EQ(m.missing_samples, c.missing) << m.loss_note();
    else EXPECT_NEAR(static_cast<double>(m.missing_samples), static_cast<double>(c.missing), 2) << m.loss_note();
    EXPECT_EQ(m.loss_note().empty(), c.missing == 0) << m.loss_note();
    if (c.late_ms(0) > 300) {  // the times the calibrations use are not mended: the motion across the pause is left out as before
      EXPECT_GE(m.long_gaps, 13u);
      EXPECT_EQ(m.lost_gaps, 0u);
    }
    // Without the stamps, what is read today is read again.
    fs::remove(dir.path() / "mav0" / "imu0" / "device_stamps.csv");
    const auto host = open_reader("euroc_asl", dir.path()).value()->read_imu("imu0", {0}).value();
    EXPECT_FALSE(host.device_clock);
    EXPECT_EQ(host.long_gaps, m.long_gaps);
    EXPECT_EQ(host.dt_max_s, m.dt_max_s);
    EXPECT_EQ(host.columns, m.columns);
    if (std::string(c.name) == "late") EXPECT_GT(host.missing_samples, 50u) << "the pattern no longer shows the mistake";
  }
}

// When the samples of an mscal recording were made (StreamTimes), against a known answer: a simulated clock 30 ppm fast,
// arrivals that are late in the ways a busy computer makes them. A clock that cannot say is named, and the arrivals stay.
TEST(StreamTimes, TheDevicesOwnClockWhereItRunsElseArrival) {
  constexpr int kN = 4000;  // 200 s at 20 Hz
  constexpr std::int64_t kStart = 1'600'000'000'000'000'000, kStep = 50'000'000;
  std::mt19937 rng(11);
  std::vector<double> u(kN), tail(kN);
  for (auto& v : u) v = std::uniform_real_distribution<double>(0, 1)(rng);
  for (auto& v : tail) v = std::exponential_distribution<double>(1 / 15.0)(rng);
  const auto at = [](const std::vector<double>& v, int k) { return v[static_cast<std::size_t>(k)]; };
  const auto late_ms = [&](int k) { return 40 + 3 * at(u, k) + (k % 1300 > 900 ? at(tail, k) : 0); };  // busy now and then
  const auto runs = [](int k) { return std::int64_t{77'000'000'000} + k * (kStep + 1500); };
  const auto jump = [&](std::int64_t by) { return [=](int k) { return runs(k) + (k < 2000 ? 0 : by); }; };
  struct Case {
    const char* name;
    std::function<std::int64_t(int)> stamp;  // -1: none
    std::function<bool(int)> keep;
    const char* reason;  // "" when the clock is used
    bool busy = true;    // the computer, now and then
  };
  const auto all = [](int) { return true; };
  const std::vector<Case> cases{
      {"runs", runs, all, ""},
      {"samples lost", runs, [](int k) { return k < 1000 || k > 1040; }, ""},
      {"counts whole milliseconds", [&](int k) { return runs(k) / 1'000'000 * 1'000'000; }, all, ""},
      {"stands still", [](int) { return std::int64_t{315964782000000000}; }, all, "its clock stands still"},
      {"starts in the middle", [&](int k) { return k < 1500 ? runs(1500) : runs(k); }, all, "its clock repeats a time"},
      {"is set by 1 s", jump(1'000'000'000), all, "its clock does not keep the computer's pace|its clock jumps"},
      {"says 1970 at first", [&](int k) { return runs(k) + (k < 600 ? 0 : 1'797'000'000'000'000'000); }, all, "its clock does not keep the computer's pace"},
      {"is set by 0.2 s", jump(200'000'000), all, "its clock jumps"},
      {"is set by 20 ms", jump(20'000'000), all, "its clock jumps"},
      {"is set back by 20 ms", jump(-20'000'000), all, "its clock jumps"},
      {"is set back by 0.2 s", jump(-200'000'000), all, "its clock goes back"},
      {"one stamp missing", [&](int k) { return k == 7 ? -1 : runs(k); }, all, "some samples have no time of its own"},
      {"no stamps", [](int) { return std::int64_t{-1}; }, all, "it has no times of its own"},
      {"twice as fast", [&](int k) { return 2 * runs(k); }, all, "its clock does not keep the computer's pace"},
      {"less even than the arrival", [&](int k) { return runs(k) + static_cast<std::int64_t>(2.4e7 * at(u, kN - 1 - k)); }, all, "its clock is less even than the arrival", false},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    TempDir dir;
    const fs::path cam = dir.path() / "mav0" / "cam0";
    std::string csv = "#timestamp [ns],filename\n", stamps = "#written [ns] (data.csv),device [ns] (empty: none reported),host receive [ns] (steady clock)\n";
    std::vector<std::int64_t> written, made;
    // The same samples as they come (KI-21), counted once a second of theirs.
    LiveStreamTimes live;
    std::int64_t last = 0, counted = 0;
    std::string timed;
    std::vector<std::pair<double, std::string>> changes;  // when what times the stream changed [s]
    std::size_t suspected = 0;
    for (int k = 0; k < kN; ++k) {
      if (!c.keep(k)) continue;
      const std::int64_t t = std::max(last + 100'000, kStart + k * kStep + static_cast<std::int64_t>(1e6 * (c.busy ? late_ms(k) : 40 + 3 * at(u, k))));
      last = t;
      written.push_back(t), made.push_back(kStart + k * kStep);
      csv += std::to_string(t) + ",a.png\n";
      const std::int64_t d = c.stamp(k);
      stamps += std::to_string(t) + "," + (d < 0 ? "" : std::to_string(d)) + ",0\n";
      live.add(t, d < 0 ? std::nullopt : std::optional<std::int64_t>(d));
      if (k % 7 == 0) live.add(t, d + 1);  // the Recorder writes no second sample of one time
      if (t - counted < 1'000'000'000) continue;
      counted = t;
      if (const auto& now = live.count().clock.timed_by; now != timed) changes.emplace_back(static_cast<double>(t - written.front()) * 1e-9, timed = now);
      suspected += live.jump_suspected() ? 1 : 0;
      EXPECT_FALSE(live.times().clock.by_stamps() && t - written.front() < 10'000'000'000) << "before there is enough to tell";
    }
    write_text(cam / "data" / "a.png", "");
    write_text(cam / "data.csv", csv);
    write_text(cam / "device_stamps.csv", stamps);
    // Not on host receive time, or not said: the times the data came with.
    EXPECT_EQ(open_reader("euroc_asl", dir.path()).value()->stream_times("cam0").clock.timed_by, "recording");
    write_text(dir.path() / "capture.json", R"({"schema":"mscal.capture/4","time_base":{"data_csv":"host_receive"}})");
    const auto reader = open_reader("euroc_asl", dir.path());
    ASSERT_TRUE(reader.ok()) << reader.error().to_string();
    const auto t = reader.value()->stream_times("cam0");
    EXPECT_EQ(t.clock.file, "mav0/cam0/device_stamps.csv");
    EXPECT_EQ(t.clock.sha256.size(), 64u);
    // At the end the two say the same, to the nanosecond.
    const auto& same = live.count();
    EXPECT_EQ(same.clock.timed_by, t.clock.timed_by);
    EXPECT_EQ(same.clock.reason, t.clock.reason);
    EXPECT_EQ(same.clock.failed, t.clock.failed);
    EXPECT_EQ(t.clock.failed, std::string(c.reason).find("its clock") == 0);  // not when a stamp is missing, or all are
    EXPECT_EQ(same.clock.drift_ppm, t.clock.drift_ppm);
    EXPECT_EQ(same.clock.host_ns, t.clock.host_ns);
    EXPECT_EQ(same.times, t.times);
    EXPECT_FALSE(live.jump_suspected());
    std::printf("  %s, as it comes:", c.name);
    for (const auto& [when, what] : changes) std::printf(" %s from %.0f s,", what.c_str(), when);
    std::printf(" a jump suspected in %zu s\n", suspected);
    // It does not go back and forth: by arrival at first, by the clock once there is enough, and by arrival for good when it fails.
    EXPECT_LE(changes.size(), 3u);
    if (!*c.reason) EXPECT_EQ(changes.size(), 2u);
    if (std::string(c.name).find("is set ") == 0) {
      ASSERT_EQ(changes.size(), 3u);
      EXPECT_GT(changes[2].first, 99);
      EXPECT_LT(changes[2].first, 125);  // set after 100 s
    }
    if (*c.reason) {
      EXPECT_EQ(t.clock.timed_by, "arrival");
      EXPECT_NE(("|" + std::string(c.reason) + "|").find("|" + t.clock.reason + "|"), std::string::npos) << t.clock.reason;
      EXPECT_EQ(t.at(written[5]), written[5]);
      continue;
    }
    ASSERT_EQ(t.clock.timed_by, "own") << t.clock.reason;
    double mean = 0, mean_arrival = 0, worst = 0, worst_arrival = 0;
    for (std::size_t i = 0; i < made.size(); ++i) {
      mean += static_cast<double>(t.at(written[i]) - made[i]) * 1e-6 / static_cast<double>(made.size());
      mean_arrival += static_cast<double>(written[i] - made[i]) * 1e-6 / static_cast<double>(made.size());
    }
    for (std::size_t i = 0; i < made.size(); ++i) {
      worst = std::max(worst, std::abs(static_cast<double>(t.at(written[i]) - made[i]) * 1e-6 - mean));
      worst_arrival = std::max(worst_arrival, std::abs(static_cast<double>(written[i] - made[i]) * 1e-6 - mean_arrival));
    }
    std::printf("  %s: drift %.2f +- %.2f ppm (true 30), worst time %.2f ms (arrival %.2f ms), constant %.1f ms\n", c.name, t.clock.drift_ppm,
                t.clock.drift_std_ppm, worst, worst_arrival, mean);
    EXPECT_NEAR(t.clock.drift_ppm, 30, 5);
    EXPECT_LT(worst, std::string(c.name) == "counts whole milliseconds" ? 1.5 : 0.7);
    EXPECT_GT(worst_arrival, 20);
    EXPECT_NEAR(mean, 40, 1);  // as the earliest arrive
  }
}

// A record holds the words of the reason only: every one that can be written is written here by the code that times a stream, and read back.
TEST(StreamTimes, WhetherAClockFailedIsReadBackFromItsReason) {
  constexpr std::int64_t kStart = 1'600'000'000'000'000'000, kMs = 1'000'000;
  const auto clock = [&](ByArrival why, bool ros) {
    if (why == ByArrival::AsTheSettingAsks) {  // written by the run (test_camera_imu_area.cpp)
      StreamClock c;
      time_by_arrival(c, why, ros);
      return c;
    }
    LiveStreamTimes live(ros);
    const int n = why == ByArrival::TooFew ? 9 : why == ByArrival::TooLittleYet ? 20 : 1200;
    const std::int64_t step = why == ByArrival::TooFew ? 2000 * kMs : 50 * kMs;
    for (int k = 0; k < n; ++k) {
      const std::int64_t even = 77'000'000'000 + k * step;
      std::optional<std::int64_t> d = even;
      switch (why) {
        case ByArrival::NoStamps: d.reset(); break;
        case ByArrival::SomeWithout: if (k == 7) d.reset(); break;
        case ByArrival::StandsStill: d = 5; break;
        case ByArrival::GoesBack: if (k == 600) d = even - step - kMs; break;
        case ByArrival::RepeatsATime: if (k == 600) d = even - step; break;
        case ByArrival::OffPace: d = 2 * even; break;
        case ByArrival::Jumps: if (k >= 400) d = even + 200 * kMs; break;
        case ByArrival::LessEven: d = even + k % 2 * 20 * kMs; break;
        case ByArrival::TooLittleYet: case ByArrival::AsTheSettingAsks: case ByArrival::TooFew: break;
      }
      live.add(kStart + k * step, d);
      if (k == 800) live.count();  // a jump is believed when it has been seen for 10 s
    }
    return live.count().clock;
  };
  const auto read = [](const StreamClock& c) {
    auto j = to_json(c);
    j["sensor"] = "IMU";
    return recorded_clock({{"stream_times", nlohmann::json::array({{{"sensor", "camera"}, {"timed_by", "own"}}, j})}}, "IMU");
  };
  std::vector<ByArrival> seen;
  for (const auto& r : arrival_reasons()) {
    const bool written = std::find(seen.begin(), seen.end(), r.why) == seen.end();  // a further row holds words of old records
    seen.push_back(r.why);
    for (const bool ros : {false, true}) {
      const std::string words = ros ? r.ros : r.own;
      SCOPED_TRACE(words);
      StreamClock c;
      c.timed_by = "arrival", c.reason = words, c.failed = r.failed;
      if (written) {
        c = clock(r.why, ros);
        EXPECT_EQ(c.timed_by, "arrival");
        EXPECT_EQ(c.reason, words);
        EXPECT_EQ(c.failed, r.failed);
      }
      EXPECT_EQ(read(c).reason, words);
      EXPECT_EQ(read(c).failed, r.failed);
    }
  }
  for (int i = 0; i <= static_cast<int>(ByArrival::LessEven); ++i) EXPECT_NE(std::find(seen.begin(), seen.end(), static_cast<ByArrival>(i)), seen.end()) << i;
  // Never guessed: other words, none, no such stream, no list.
  StreamClock other;
  other.timed_by = "arrival";
  for (const char* words : {"", "its clock jumps now and then", "its clock"}) {
    other.reason = words;
    EXPECT_FALSE(read(other).failed) << words;
  }
  EXPECT_EQ(recorded_clock({{"stream_times", nlohmann::json::array()}}, "IMU").timed_by, "recording");
  EXPECT_FALSE(recorded_clock({}, "IMU").failed);
}

// The IMU's times after the change, with what is measured from them: an arrival that was held up is no gap any more.
TEST(StreamTimes, AnImuHeldUpHasNoGapInItsOwnTimes) {
  TempDir dir;
  std::string csv = "#timestamp [ns],wx,wy,wz,ax,ay,az\n", stamps = "#written,device,host\n";
  std::int64_t last = 0;
  for (int k = 0; k < 4000; ++k) {
    const std::int64_t made = 1'600'000'000'000'000'000 + k * 10'000'000LL;
    const std::int64_t t = std::max(last + 1000, made + static_cast<std::int64_t>(1e6 * std::max(0.0, 300.0 - 9.0 * (k % 1000))));
    last = t;
    csv += std::to_string(t) + "," + std::to_string(k) + ",0,0,0,0,9.81\n";
    if (k == 50) csv += std::to_string(t + 10) + ",nan,0,0,0,0,9.81\n", stamps += std::to_string(t + 10) + ",5500000,0\n";
    stamps += std::to_string(t) + "," + std::to_string(5'000'000'000 + k * 10'000'000LL) + ",0\n";
  }
  // A row without a usable sample keeps its place in the stamps too.
  const auto bad = stamps.find(",5500000,");
  stamps.replace(bad, 9, "," + std::to_string(5'000'000'000 + 50 * 10'000'000LL + 10) + ",");
  {  // in the order of data.csv
    const auto b = stamps.rfind('\n', bad) + 1, e = stamps.find('\n', b) + 1, n = stamps.find('\n', e) + 1;
    stamps = stamps.substr(0, b) + stamps.substr(e, n - e) + stamps.substr(b, e - b) + stamps.substr(n);
  }
  write_text(dir.path() / "mav0" / "imu0" / "data.csv", csv);
  write_text(dir.path() / "mav0" / "imu0" / "device_stamps.csv", stamps);
  write_text(dir.path() / "capture.json", R"({"schema":"mscal.capture/4","time_base":{"data_csv":"host_receive"}})");
  const auto reader = open_reader("euroc_asl", dir.path());
  ASSERT_TRUE(reader.ok()) << reader.error().to_string();
  const auto before = reader.value()->read_imu("imu0", {0, -1}).value();
  EXPECT_GE(before.long_gaps, 3u);
  auto after = before;
  const auto t = reader.value()->stream_times("imu0");
  ASSERT_EQ(t.clock.timed_by, "own") << t.clock.reason;
  t.apply(after);
  EXPECT_EQ(after.long_gaps, 0u);
  EXPECT_NEAR(after.dt_max_s, 0.010, 1e-4);
  EXPECT_NEAR(after.dt_mean_s, 0.010, 1e-5);
  EXPECT_EQ(after.missing_samples, before.missing_samples);
  EXPECT_EQ(after.columns[0], before.columns[0]);
  EXPECT_NEAR(after.columns[1][3000], 30.0, 0.002);
  EXPECT_EQ(after.columns[1][0], 0.0);
}

TEST(StreamTimes, TheNoteNamesTheClockOfEachStream) {
  using nlohmann::json;
  const auto note = [](const json& list) { return stream_times_note({{"stream_times", list}}); };
  EXPECT_EQ(stream_times_note(json()), "");  // a run from before
  EXPECT_EQ(stream_times_note(json::object()), "");
  EXPECT_EQ(note(json::array({{{"sensor", "camera"}, {"timed_by", "recording"}}})), "");
  EXPECT_EQ(note(json::array({{{"sensor", "camera"}, {"timed_by", "own"}}, {{"sensor", "IMU"}, {"timed_by", "arrival"}, {"reason", "its clock stands still"}}})),
            "Timed: camera by its own clock, IMU by arrival (its clock stands still)");
  // Stamps a ROS driver gave are not called the device's: it does not say whose clock they are from.
  TempDir dir;
  std::string csv = "#t,f\n", stamps = "#w,d,h\n";
  for (int k = 0; k < 200; ++k) {
    csv += std::to_string(1'600'000'000'000'000'000 + k * 50'000'000LL + k % 7 * 1'000'000) + ",a.png\n";
    stamps += std::to_string(1'600'000'000'000'000'000 + k * 50'000'000LL + k % 7 * 1'000'000) + "," + std::to_string(5 + k * 50'000'000LL) + ",0\n";
  }
  write_text(dir.path() / "mav0" / "cam0" / "data" / "a.png", "");
  write_text(dir.path() / "mav0" / "cam0" / "data.csv", csv);
  write_text(dir.path() / "mav0" / "cam0" / "device_stamps.csv", stamps);
  write_text(dir.path() / "capture.json", R"({"schema":"mscal.capture/4","device":{"adapter":"ros2"},"time_base":{"data_csv":"host_receive"}})");
  auto e = to_json(open_reader("euroc_asl", dir.path()).value()->stream_times("cam0").clock);
  EXPECT_EQ(e["timed_by"], "ros_header") << e.dump();
  EXPECT_TRUE(e.contains("drift_ppm"));
  e["sensor"] = "camera";
  EXPECT_EQ(note(json::array({e})), "Timed: camera by its ROS stamp");
}

// The .npy reader leaves out a row that is not finite as the CSV readers do: one NaN would reach every sum.
TEST(ImuRows, NpyRowsThatAreNotFiniteAreLeftOut) {
  TempDir dir;
  std::vector<double> d;
  for (int k = 0; k < 400; ++k) {
    for (const double v : {1000.0 + 0.005 * k, k == 100 ? std::nan("") : 0.1, 0.2, 0.3, 0.0, 0.0, 9.81}) d.push_back(v);
  }
  d[0] = std::nan("");  // the first row's time
  std::string header = "{'descr': '<f8', 'fortran_order': False, 'shape': (400, 7), }";
  header += std::string(118 - header.size() - 1, ' ') + "\n";
  std::ofstream f(dir.path() / "imu.npy", std::ios::binary);
  f << "\x93NUMPY" << '\x01' << '\0' << static_cast<char>(header.size()) << '\0' << header;
  f.write(reinterpret_cast<const char*>(d.data()), static_cast<std::streamsize>(d.size() * sizeof(double)));
  f.close();
  auto r = open_reader("tum_vi_npy", dir.path() / "imu.npy");
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  const auto c = r.value()->read_imu("imu", {-1, 0}).value();
  EXPECT_EQ(c.count, 398u);
  EXPECT_EQ(c.unusable_rows, 2u);
  EXPECT_NEAR(c.dt_max_s, 0.010, 1e-6);
  for (const double v : c.columns[0]) ASSERT_TRUE(std::isfinite(v));
  for (const double v : c.columns[1]) ASSERT_EQ(v, 0.1);
  // Read in two parts, as the capture review does: each bad row counts once.
  const auto a = r.value()->read_imu("imu", {0}, 0, 0.4925).value(), b = r.value()->read_imu("imu", {0}, 0.4925, 0).value();
  EXPECT_EQ(a.count + b.count, 398u);
  EXPECT_EQ(a.unusable_rows + b.unusable_rows, 2u);
}

TEST(KittiRaw, TimestampCountMismatchIsAnError) {
  TempDir dir;
  fs::create_directories(dir.path() / "velodyne_points" / "data");
  write_text(dir.path() / "velodyne_points" / "data" / "0000000000.txt", "1 2 3 0\n");
  write_text(dir.path() / "velodyne_points" / "timestamps.txt", "2011-09-26 15:52:40.1\n2011-09-26 15:52:40.2\n");
  EXPECT_FALSE(open_reader("kitti_raw", dir.path()).ok());
}

// A number in the data that does not fit the type it is read into is an input problem, not a crash:
// std::stoll and std::stoull threw std::out_of_range and aborted mscal on both of these (KI-10).
TEST(ImageFolder, FileNamesTooLargeForATimestampAreNotTimestamps) {
  TempDir dir;
  const cv::Mat img(16, 24, CV_8UC1, cv::Scalar(128));
  for (const char* stem : {"00000000000000000001", "12345678901234567890", "99999999999999999999"}) {
    ASSERT_TRUE(cv::imwrite((dir.path() / (std::string(stem) + ".png")).string(), img));
  }
  auto r = open_reader("image_folder", dir.path());
  ASSERT_TRUE(r.ok()) << r.error().to_string();
  auto frames = r.value()->image_frames("images");
  ASSERT_TRUE(frames.ok()) << frames.error().to_string();
  ASSERT_EQ(frames.value().size(), 3u);
  for (const auto& f : frames.value()) {
    EXPECT_EQ(f.timestamp_ns, 0) << f.path.string() << ": a 20-digit name is not a nanosecond stamp, so the "
                                    "folder has no timestamps at all (dataset timing says so)";
  }
}

TEST(TumViNpy, AShapeTooLargeToHoldIsRefused) {
  TempDir dir;
  const fs::path file = dir.path() / "imu.npy";
  std::string header = "{'descr': '<f8', 'fortran_order': False, 'shape': (99999999999999999999999, 7), }";
  header.append(64 - ((10 + header.size() + 1) % 64), ' ');
  header += "\n";
  std::ofstream out(file, std::ios::binary);
  const std::string magic = std::string("\x93NUMPY", 6) + std::string("\x01\x00", 2);
  const auto len = static_cast<std::uint16_t>(header.size());
  out.write(magic.data(), static_cast<std::streamsize>(magic.size()));
  out.put(static_cast<char>(len & 0xff));
  out.put(static_cast<char>(len >> 8));
  out << header << std::string(64, '\0');
  out.close();
  auto r = open_reader("tum_vi_npy", file);
  ASSERT_FALSE(r.ok()) << "a shape of 1e23 rows must be refused, not read";
  EXPECT_EQ(r.error().code, "data.format");
}

}  // namespace
}  // namespace mscal::data

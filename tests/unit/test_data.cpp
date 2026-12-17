// Dataset readers on small generated folders.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <functional>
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

// Device layer without hardware (synthetic tests): the gates stay closed by default, a replayed dataset
// records back byte-identically, the simulated rig's clocks are kept apart (host receive time in
// data.csv, device stamps beside it), drops are counted, and a recording is an ordinary dataset the
// engine imports and the existing review sessions open.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iterator>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/devices/gates.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/imu_capture.hpp"
#include "mscal/engine/recording.hpp"

namespace mscal {
namespace {

namespace fs = std::filesystem;
using model::Json;

class Devices : public ::testing::Test {
 protected:
  void SetUp() override { base_ = fs::temp_directory_path() / ("mscal_devices_" + new_id("t")); }
  void TearDown() override { fs::remove_all(base_); }
  fs::path base_;
};

std::string slurp(const fs::path& p) {
  std::ifstream f(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

std::vector<std::vector<std::string>> csv_rows(const fs::path& p) {
  std::vector<std::vector<std::string>> rows;
  std::ifstream f(p);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) cells.push_back(c);
    rows.push_back(cells);
  }
  return rows;
}

// A small ASL recording: 10 PNG frames at 20 Hz, 200 IMU samples at 200 Hz, 5 timed scans at 10 Hz.
void write_asl(const fs::path& root) {
  const fs::path m = root / "mav0";
  fs::create_directories(m / "cam0" / "data");
  fs::create_directories(m / "imu0");
  fs::create_directories(m / "lidar0" / "data");
  const long long t0 = 1'600'000'000'000'000'000LL;
  std::ofstream cams(m / "cam0" / "data.csv");
  cams << "#timestamp [ns],filename\n";
  for (int i = 0; i < 10; ++i) {
    cv::Mat img(48, 64, CV_8UC1, cv::Scalar(i * 20));
    cv::circle(img, {10 + 4 * i, 20}, 5, cv::Scalar(255), -1);
    const long long t = t0 + i * 50'000'000LL;
    cv::imwrite((m / "cam0" / "data" / (std::to_string(t) + ".png")).string(), img);
    cams << t << "," << t << ".png\n";
  }
  std::ofstream imu(m / "imu0" / "data.csv");
  imu << "#timestamp [ns],wx,wy,wz,ax,ay,az\n";
  for (int k = 0; k < 200; ++k) {
    imu << t0 + k * 5'000'000LL << "," << 0.1 * std::sin(k * 0.1) << ",0.25," << -0.0991 << ",0.01," << 0.02 * k << ",9.81\n";
  }
  std::ofstream lid(m / "lidar0" / "data.csv");
  lid << "#timestamp [ns],filename\n";
  for (int s = 0; s < 5; ++s) {
    const long long t = t0 + s * 100'000'000LL;
    std::ofstream f(m / "lidar0" / "data" / (std::to_string(t) + ".xyzit"), std::ios::binary);
    for (int p = 0; p < 50; ++p) {
      const float rec[5] = {static_cast<float>(p) * 0.1f, 2.0f + static_cast<float>(s), -0.5f, 10.0f + static_cast<float>(p), static_cast<float>(p) * 1e-3f};
      f.write(reinterpret_cast<const char*>(rec), sizeof(rec));
    }
    lid << t << "," << t << ".xyzit\n";
  }
}

TEST_F(Devices, GatesAreClosedByDefaultAndFailClosed) {
  fs::create_directories(base_);
  EXPECT_FALSE(devices::read_hardware_policy(base_ / "missing.json").hardware_enabled);
  std::ofstream(base_ / "wrong.json") << R"({"hardware_enabled": true})";  // no schema
  EXPECT_FALSE(devices::read_hardware_policy(base_ / "wrong.json").hardware_enabled);
  std::ofstream(base_ / "broken.json") << "{hardware_enabled: true";
  EXPECT_FALSE(devices::read_hardware_policy(base_ / "broken.json").hardware_enabled);
  std::ofstream(base_ / "open.json") << R"({"schema": "mscal.hardware_policy/1", "hardware_enabled": true})";
  const auto open = devices::read_hardware_policy(base_ / "open.json");  // a test file, not this machine's policy
  EXPECT_TRUE(open.hardware_enabled);
  EXPECT_FALSE(open.configuration_enabled);
  // The open policy goes to open_hardware only in a build without adapters, where the build gate refuses
  // first (in an adapter build it would reach the adapter; test_devices_pylon covers that build).
  if (devices::compiled_adapters().empty()) {
    for (const auto& policy : {devices::HardwarePolicy{}, open}) {
      auto d = devices::open_hardware("pylon", "", policy);
      ASSERT_FALSE(d.ok());
      EXPECT_EQ(d.error().code, "device.gate.build");
    }
  }
}

TEST_F(Devices, ReplayRecordsBackIdenticallyAndImportsWithItsTimeBase) {
  write_asl(base_ / "src");
  auto dev = devices::make_replay_device(base_ / "src", "euroc_asl");
  ASSERT_TRUE(dev.ok()) << dev.error().to_string();
  for (const auto& s : dev.value()->streams()) EXPECT_EQ(s.device_clock, "dataset:src");
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.time_base = devices::TimeBase::Device;  // one known clock: allowed
  req.options.wait_when_full = true;
  req.options.queue_capacity = 8;
  auto sum = engine::record(*dev.value(), req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().dropped(), 0u);
  EXPECT_EQ(sum.value().streams.at("cam0").written, 10u);
  EXPECT_EQ(sum.value().streams.at("imu0").written, 200u);
  EXPECT_EQ(sum.value().streams.at("lidar0").written, 5u);
  // Timestamps identical; images byte-identical; IMU values and clouds equal.
  for (const char* s : {"cam0", "imu0", "lidar0"}) {
    const auto a = csv_rows(base_ / "src" / "mav0" / s / "data.csv"), b = csv_rows(base_ / "rec" / "mav0" / s / "data.csv");
    ASSERT_EQ(a.size(), b.size()) << s;
    for (std::size_t i = 0; i < a.size(); ++i) {
      EXPECT_EQ(a[i][0], b[i][0]) << s << " row " << i;
      if (std::string(s) == "imu0") {
        for (std::size_t c = 1; c < 7; ++c) EXPECT_EQ(std::stod(a[i][c]), std::stod(b[i][c])) << "row " << i << " col " << c;
      }
    }
  }
  for (const auto& e : fs::directory_iterator(base_ / "src" / "mav0" / "cam0" / "data")) {
    EXPECT_EQ(slurp(e.path()), slurp(base_ / "rec" / "mav0" / "cam0" / "data" / e.path().filename()));
  }
  for (const auto& e : fs::directory_iterator(base_ / "src" / "mav0" / "lidar0" / "data")) {
    const auto a = data::read_cloud(e.path()), b = data::read_cloud(base_ / "rec" / "mav0" / "lidar0" / "data" / e.path().filename());
    ASSERT_TRUE(a.ok() && b.ok());
    EXPECT_EQ(a.value().points, b.value().points);
    EXPECT_EQ(a.value().time_s, b.value().time_s);
  }
  // An ordinary dataset: the engine imports it, and the record names the time base from capture.json.
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  ASSERT_TRUE(eng->add_sensor("imu0", model::SensorRole::Imu).ok());
  engine::DatasetImport di;
  di.path = base_ / "rec";
  di.reader = "euroc_asl";
  di.bindings = {{"imu0", "imu0"}};
  auto d = eng->import_dataset(di);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_EQ(d.value().time_base.value("clock_domain", ""), "dataset:src");
  EXPECT_EQ(d.value().time_base.value("source", ""), "capture.json");
}

TEST_F(Devices, HostReceiveTimeKeepsEachDeviceClockBesideTheData) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(20));
  // Two clocks: recording on the devices' own time is refused.
  devices::RecordOptions bad;
  bad.out_dir = base_ / "refused";
  bad.time_base = devices::TimeBase::Device;
  auto refused = devices::Recorder::create(*dev, bad);
  ASSERT_FALSE(refused.ok());
  EXPECT_EQ(refused.error().code, "record.time_base");
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.wait_when_full = true;
  auto sum = engine::record(*dev, req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().dropped(), 0u);
  EXPECT_EQ(sum.value().streams.at("imu0").written, 4000u);
  const Json m = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(m["schema"], "mscal.capture/1");
  EXPECT_EQ(m["time_base"]["data_csv"], "host_receive");
  EXPECT_EQ(m["streams"][0]["device_clock"], "device:camera since power-on");
  EXPECT_EQ(m["streams"][1]["device_clock"], "device:imu since power-on");
  // The IMU's own clock runs 30 ppm fast against the host: visible in device_stamps.csv, not in data.csv.
  const auto rows = csv_rows(base_ / "rec" / "mav0" / "imu0" / "device_stamps.csv");
  ASSERT_EQ(rows.size(), 4000u);
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  const double x0 = std::stod(rows[0][0]), y0 = std::stod(rows[0][1]);
  for (const auto& r : rows) {
    const double x = (std::stod(r[0]) - x0) * 1e-9, y = (std::stod(r[1]) - y0) * 1e-9;
    sx += x, sy += y, sxx += x * x, sxy += x * y;
  }
  const double n = static_cast<double>(rows.size());
  const double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
  std::printf("device clock vs host receive: slope %.7f (simulated 1.0000300), first device stamp %.3f s\n", slope, y0 * 1e-9);
  EXPECT_NEAR(slope, 1.00003, 5e-6);  // regression guard on a simulation, not a hardware property
  EXPECT_NEAR(y0 * 1e-9, 87.25, 0.01);
  // data.csv: one increasing host base per stream.
  for (const char* s : {"cam0", "imu0"}) {
    const auto d = csv_rows(base_ / "rec" / "mav0" / s / "data.csv");
    for (std::size_t i = 1; i < d.size(); ++i) ASSERT_LT(std::stoll(d[i - 1][0]), std::stoll(d[i][0])) << s;
  }
}

TEST_F(Devices, DropsAreCountedAndMatchTheFiles) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(3));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.queue_capacity = 4;  // a live-like recorder that cannot keep up with a source this fast
  auto sum = engine::record(*dev, req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_GT(sum.value().dropped(), 0u);
  const Json m = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(m["dropped_total"].get<std::size_t>(), sum.value().dropped());
  for (const auto& s : m["streams"]) {
    EXPECT_EQ(s["received"].get<std::size_t>(), s["written"].get<std::size_t>() + s["dropped_queue"].get<std::size_t>() +
                                                     s["dropped_time"].get<std::size_t>());
    EXPECT_EQ(csv_rows(base_ / "rec" / "mav0" / s["name"].get<std::string>() / "data.csv").size(), s["written"].get<std::size_t>());
  }
}

TEST_F(Devices, ARecordingFeedsTheExistingReviewSession) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(10));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.wait_when_full = true;
  ASSERT_TRUE(engine::record(*dev, req).ok());
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  ASSERT_TRUE(eng->add_sensor("imu0", model::SensorRole::Imu).ok());
  ASSERT_TRUE(eng->add_sensor("cam0", model::SensorRole::Camera).ok());
  engine::DatasetImport di;
  di.path = base_ / "rec";
  di.reader = "euroc_asl";
  di.bindings = {{"imu0", "imu0"}, {"cam0", "cam0"}};
  const auto d = eng->import_dataset(di).value();
  EXPECT_EQ(d.time_base.value("clock_domain", ""), "host_receive_utc");
  auto s = engine::ImuCaptureSession::open(*eng, d.id, "imu0");
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  const auto st = s.value()->status();
  std::printf("IMU review of the recording: %.1f s at %.1f Hz, jitter ratio %.3f\n", st.length_s, st.rate_hz, st.jitter_ratio);
  EXPECT_NEAR(st.rate_hz, 200.0, 2.0);  // host receive times carry the simulated latency jitter
  EXPECT_NEAR(st.length_s, 10.0, 0.1);
  EXPECT_FALSE(st.enough);  // a moving rig is not an IMU noise recording
}

TEST_F(Devices, RecordStopsAtItsDurationForARealTimeSource) {
  write_asl(base_ / "src");
  devices::ReplayOptions ro;
  ro.speed = 1;  // real time: the 1 s recording takes 1 s
  auto dev = devices::make_replay_device(base_ / "src", "euroc_asl", ro);
  ASSERT_TRUE(dev.ok());
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.max_duration_s = 0.3;
  auto sum = engine::record(*dev.value(), req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_GT(sum.value().streams.at("imu0").written, 0u);
  EXPECT_LT(sum.value().streams.at("imu0").written, 200u);
}

}  // namespace
}  // namespace mscal

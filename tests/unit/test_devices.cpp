// Device layer without hardware (synthetic tests): the gates stay closed by default, a replayed dataset
// records back byte-identically, the simulated rig's clocks are kept apart (host receive time in
// data.csv, device stamps beside it), drops are counted, and a recording is an ordinary dataset the
// engine imports and the existing review sessions open.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iterator>
#include <sstream>
#include <thread>

#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/devices/gates.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/imu_capture.hpp"
#include "mscal/engine/recording.hpp"

#include "manifest_golden.hpp"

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

// Whoever looks on while a recording is made sees every sample that is written, and can end it, with a reason.
TEST_F(Devices, TheManifestOfAReplayAndOfTheSimulatedRigIsAsBefore) {
  write_asl(base_ / "src");
  auto replay = devices::make_replay_device(base_ / "src", "euroc_asl", {});
  ASSERT_TRUE(replay.ok());
  auto mock = devices::make_mock_device(devices::mock_camera_imu_rig(1.5));
  for (auto& [name, dev] : {std::pair{"replay", replay.value().get()}, std::pair{"mock", mock.get()}}) {
    engine::RecordRequest req;
    req.options.out_dir = base_ / name;
    req.options.wait_when_full = true;
    auto sum = engine::record(*dev, req);
    ASSERT_TRUE(sum.ok()) << sum.error().to_string();
    testing_golden::expect_manifest_as_before(base_ / name, name);
  }
}

TEST_F(Devices, AnObserverSeesWhatIsRecordedAndCanEndIt) {
  struct Watch final : engine::RecordObserver {
    std::string refuse, reason, order;
    std::atomic<std::size_t> images{0}, imus{0};
    std::size_t stop_after = 0;  // images; 0: never
    Status opened(const devices::Device& d) override {
      order += d.streams().empty() ? "-" : "o";
      return refuse.empty() ? ok_status() : Status(make_error("test.refused", refuse));
    }
    void recording() override { order += "r"; }
    bool goes_on() override { return stop_after == 0 || images < stop_after; }
    std::string ended() override { return order += "e", reason; }
    void image(const devices::ImageSample& s) override { images += s.data.empty() ? 0 : 1; }
    void imu(const devices::ImuSample&) override { ++imus; }
  };
  const auto request = [&](const char* dir) {
    engine::RecordRequest r;
    r.options.out_dir = base_ / dir;
    r.options.wait_when_full = true;
    return r;
  };
  write_asl(base_ / "src");
  Watch all;
  auto sum = engine::record(*devices::make_replay_device(base_ / "src", "euroc_asl").value(), request("all"), nullptr, &all);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(all.order, "ore");
  EXPECT_EQ(all.images, sum.value().streams.at("cam0").written);
  EXPECT_EQ(all.imus, sum.value().streams.at("imu0").written);
  EXPECT_EQ(sum.value().state, "complete");

  Watch refused;
  refused.refuse = "no";
  sum = engine::record(*devices::make_replay_device(base_ / "src", "euroc_asl").value(), request("refused"), nullptr, &refused);
  ASSERT_FALSE(sum.ok());
  EXPECT_EQ(sum.error().message, "no");
  EXPECT_EQ(refused.order, "o");
  EXPECT_FALSE(fs::exists(base_ / "refused"));

  Watch some;
  some.stop_after = 3, some.reason = "seen enough";
  devices::ReplayOptions slow;
  slow.speed = 0.2;  // 10 images, 50 ms apart: 2.5 s
  sum = engine::record(*devices::make_replay_device(base_ / "src", "euroc_asl", slow).value(), request("some"), nullptr, &some);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().state, "stopped");
  EXPECT_EQ(sum.value().stop_reason, "seen enough");
  EXPECT_LT(sum.value().streams.at("cam0").written, 10u);
  EXPECT_EQ(some.images, sum.value().streams.at("cam0").written);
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
  EXPECT_EQ(m["schema"], "mscal.capture/5");
  EXPECT_EQ(m["state"], "complete");
  EXPECT_EQ(sum.value().state, "complete");
  EXPECT_EQ(m["streams"][1]["write_errors"], 0);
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

// KI-28: what the devices stamped, and how late each sample came, is played again as it was recorded.
TEST_F(Devices, AReplayHandsOnTheRecordedStampsWhereThereAreAny) {
  auto mock = devices::make_mock_device(devices::mock_camera_imu_rig(3));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "first";
  req.options.wait_when_full = true;
  ASSERT_TRUE(engine::record(*mock, req).ok());
  const auto stamps_of = [&](const char* rec, const char* stream) { return csv_rows(base_ / rec / "mav0" / stream / "device_stamps.csv"); };
  {  // one sample that the device gave no stamp
    const fs::path f = base_ / "first" / "mav0" / "cam0" / "device_stamps.csv";
    std::istringstream in(slurp(f));
    std::ofstream out(base_ / "edited.csv");
    std::size_t row = 0;
    for (std::string l; std::getline(in, l);) {
      const auto a = l.find(','), b = l.find(',', a + 1);
      out << (!l.empty() && l[0] != '#' && ++row == 5 ? l.substr(0, a + 1) + l.substr(b) : l) << "\n";
    }
    out.close();
    fs::rename(base_ / "edited.csv", f);
  }
  const auto replayed = [&](const char* from, const char* to, bool recorded, double speed) {
    devices::ReplayOptions ro;
    ro.recorded_stamps = recorded, ro.speed = speed;
    auto dev = devices::make_replay_device(base_ / from, "euroc_asl", ro);
    ASSERT_TRUE(dev.ok()) << dev.error().to_string();
    req.options.out_dir = base_ / to;
    ASSERT_TRUE(engine::record(*dev.value(), req).ok());
  };
  replayed("first", "again", true, 0);
  replayed("first", "slower", true, 2);
  for (const char* to : {"again", "slower"}) {
    for (const char* s : {"cam0", "imu0"}) {
      SCOPED_TRACE(std::string(to) + " " + s);
      const auto a = stamps_of("first", s), b = stamps_of(to, s);
      ASSERT_EQ(a.size(), b.size());
      ASSERT_GT(a.size(), 10u);
      for (std::size_t i = 0; i < a.size(); ++i) {
        ASSERT_EQ(a[i][1], b[i][1]) << i;  // the stamp, also the one that is missing
        ASSERT_EQ(std::stoll(a[i][0]) - std::stoll(a[0][0]), std::stoll(b[i][0]) - std::stoll(b[0][0])) << i;  // and when it arrived
      }
    }
    EXPECT_EQ(stamps_of(to, "cam0")[4][1], "");
    // Camera and IMU are as far apart as they were.
    const auto apart = [&](const char* rec) { return std::stoll(stamps_of(rec, "cam0")[0][0]) - std::stoll(stamps_of(rec, "imu0")[0][0]); };
    EXPECT_EQ(apart("first"), apart(to));
  }
  replayed("first", "plain", false, 0);  // not asked for: the times in the data are the stamps, as before
  EXPECT_EQ(stamps_of("plain", "imu0")[7][1], csv_rows(base_ / "first" / "mav0" / "imu0" / "data.csv")[7][0]);
  write_asl(base_ / "src");  // a dataset that has none
  replayed("src", "none", true, 0);
  EXPECT_EQ(stamps_of("none", "imu0")[7][1], csv_rows(base_ / "src" / "mav0" / "imu0" / "data.csv")[7][0]);
  devices::ReplayOptions ro;
  ro.recorded_stamps = true, ro.clocks["imu0"] = {};
  EXPECT_FALSE(devices::make_replay_device(base_ / "first", "euroc_asl", ro).ok());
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

// ---- recording reliability (docs/devices.md "Reliability"): simulated rig only, faults injected in a child process.

engine::DatasetImport asl_import(const fs::path& dir) {
  engine::DatasetImport di;
  di.path = dir;
  di.reader = "euroc_asl";
  return di;
}

std::int64_t utc_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

TEST_F(Devices, TheManifestExistsFromTheStartAndStatesTheEnd) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(2));
  devices::RecordOptions o;
  o.out_dir = base_ / "rec";
  o.wait_when_full = true;
  auto rec = devices::Recorder::create(*dev, o);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  const Json at_start = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(at_start["schema"], "mscal.capture/5");
  EXPECT_EQ(at_start["state"], "recording");
  EXPECT_EQ(at_start["writer"]["pid"].get<long long>(), static_cast<long long>(::getpid()));
  // Being recorded: not interrupted, never recovered.
  EXPECT_TRUE(devices::recording_in_progress(base_ / "rec"));
  EXPECT_FALSE(devices::needs_recovery(base_ / "rec"));
  auto live = devices::recover_recording(base_ / "rec");
  ASSERT_FALSE(live.ok());
  EXPECT_EQ(live.error().code, "record.in_progress");
  ASSERT_TRUE(dev->open().ok());
  ASSERT_TRUE(dev->start(*rec.value()).ok());
  while (!dev->wait_finished(0.05)) {
  }
  dev->stop();
  auto sum = rec.value()->finish();
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().state, "complete");
  EXPECT_FALSE(devices::recording_in_progress(base_ / "rec"));
  EXPECT_FALSE(devices::needs_recovery(base_ / "rec"));
  auto c = devices::check_recording(base_ / "rec");
  ASSERT_TRUE(c.ok());
  EXPECT_TRUE(c.value().ok()) << (c.value().problems.empty() ? "" : c.value().problems.front());
  EXPECT_EQ(c.value().streams.at("imu0").rows, 400u);
  EXPECT_EQ(c.value().streams.at("cam0").rows, 40u);
  // A finished recording is never rewritten.
  auto r = devices::recover_recording(base_ / "rec");
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, "record.recover");
}

TEST_F(Devices, RecoverKeepsOnlyCompleteRowsAndRecountsThem) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(2));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.wait_when_full = true;
  ASSERT_TRUE(engine::record(*dev, req).ok());
  const fs::path mav0 = base_ / "rec" / "mav0";
  // What a killed process leaves: the manifest of the last flush, a cut IMU row, an image row whose file never
  // arrived, a cut image file, an image file whose row was never flushed.
  Json m = Json::parse(slurp(base_ / "rec" / "capture.json"));
  m["state"] = "recording";
  std::ofstream(base_ / "rec" / "capture.json") << m.dump(2);
  std::ofstream(mav0 / "imu0" / "data.csv", std::ios::app) << "99999999999999999999,0.1,0.2";
  const auto cam = csv_rows(mav0 / "cam0" / "data.csv");
  fs::remove(mav0 / "cam0" / "data" / cam[10][1]);
  const fs::path cut = mav0 / "cam0" / "data" / cam[20][1];
  fs::resize_file(cut, fs::file_size(cut) - 20);
  fs::copy_file(mav0 / "cam0" / "data" / cam[30][1], mav0 / "cam0" / "data" / "99999999999999999999.png");

  auto before = devices::check_recording(base_ / "rec");
  ASSERT_TRUE(before.ok());
  EXPECT_FALSE(before.value().ok());
  EXPECT_EQ(before.value().streams.at("imu0").truncated_rows, 1u);
  EXPECT_EQ(before.value().streams.at("cam0").missing_files, 2u);
  EXPECT_EQ(before.value().streams.at("cam0").files_without_row, 1u);
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto refused = eng->import_dataset(asl_import(base_ / "rec"));
  ASSERT_FALSE(refused.ok());
  EXPECT_EQ(refused.error().code, "dataset.interrupted");

  auto after = devices::recover_recording(base_ / "rec");
  ASSERT_TRUE(after.ok()) << after.error().to_string();
  EXPECT_TRUE(after.value().ok()) << (after.value().problems.empty() ? "" : after.value().problems.front());
  EXPECT_EQ(after.value().state, "interrupted");
  EXPECT_EQ(after.value().streams.at("imu0").rows, 400u);
  EXPECT_EQ(after.value().streams.at("cam0").rows, 38u);
  const Json r = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(r["recovered"]["streams"]["cam0"]["rows_dropped_file_missing_or_incomplete"], 2);
  EXPECT_EQ(r["recovered"]["streams"]["cam0"]["files_without_row"], 1);
  EXPECT_EQ(r["recovered"]["streams"]["imu0"]["rows_dropped_truncated"], 1);
  EXPECT_TRUE(fs::exists(mav0 / "cam0" / "data" / "99999999999999999999.png"));  // reported, never deleted
  EXPECT_EQ(csv_rows(mav0 / "cam0" / "device_stamps.csv").size(), 38u);
  auto d = eng->import_dataset(asl_import(base_ / "rec"));
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_EQ(d.value().metadata["capture_state"], "interrupted");
  EXPECT_FALSE(devices::recover_recording(base_ / "rec").ok());  // once
}

TEST_F(Devices, AKilledRecordingLosesAtMostOneFlushIntervalAndIsRecovered) {
  const fs::path dir = base_ / "rec";
  const double flush_s = 0.25;
  const pid_t pid = fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {  // the recording process: a live-like simulated rig, killed below
    auto o = devices::mock_camera_imu_rig(30);
    o.realtime = true;
    auto dev = devices::make_mock_device(o);
    engine::RecordRequest req;
    req.options.out_dir = dir;
    req.options.flush_interval_s = flush_s;
    req.options.min_free_bytes = 0;
    (void)engine::record(*dev, req);
    _exit(0);
  }
  for (int i = 0; i < 200 && !fs::exists(dir / "capture.json"); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  // While the child records: in progress, so neither recovered nor imported nor called interrupted.
  EXPECT_TRUE(devices::recording_in_progress(dir));
  EXPECT_FALSE(devices::needs_recovery(dir));
  auto live = devices::recover_recording(dir);
  ASSERT_FALSE(live.ok());
  EXPECT_EQ(live.error().code, "record.in_progress");
  auto live_check = devices::check_recording(dir);
  ASSERT_TRUE(live_check.ok());
  EXPECT_EQ(live_check.value().state, "recording (in progress)");
  {
    auto eng = engine::Engine::create_workspace(base_ / "ws_live", "live", model::WorkspaceKind::Project).value();
    auto refused = eng->import_dataset(asl_import(dir));
    ASSERT_FALSE(refused.ok());
    EXPECT_EQ(refused.error().code, "dataset.recording");
  }
  const std::int64_t killed_at = utc_now_ns();
  ASSERT_EQ(kill(pid, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  ASSERT_TRUE(WIFSIGNALED(status));

  EXPECT_FALSE(devices::recording_in_progress(dir));  // the kernel released the dead process's lock
  EXPECT_TRUE(devices::needs_recovery(dir));
  EXPECT_EQ(devices::capture_state(dir), "recording");
  auto rec = devices::recover_recording(dir);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  EXPECT_TRUE(rec.value().ok()) << (rec.value().problems.empty() ? "" : rec.value().problems.front());
  const auto imu = csv_rows(dir / "mav0" / "imu0" / "data.csv");
  ASSERT_FALSE(imu.empty());
  const double lost_s = static_cast<double>(killed_at - std::stoll(imu.back()[0])) * 1e-9;
  std::printf("killed after 1.5 s: IMU rows kept %zu, camera rows kept %zu, last IMU row %.3f s before the kill\n", imu.size(),
              rec.value().streams.at("cam0").rows, lost_s);
  EXPECT_GT(imu.size(), 150u);              // ~1.25 s of 200 Hz survived
  EXPECT_LT(lost_s, flush_s + 0.5);         // at most one flush interval (+ scheduling slack) lost
  EXPECT_GT(rec.value().streams.at("cam0").rows, 15u);
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto d = eng->import_dataset(asl_import(dir));
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_EQ(d.value().metadata["capture_state"], "interrupted");
}

TEST_F(Devices, AWriteErrorStopsTheRecordingAndItsCountsAreRepaired) {
  const fs::path dir = base_ / "rec";
  constexpr rlim_t kLimit = 64 * 1024;  // per file: the IMU rows of 10 s outgrow it
  const pid_t pid = fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    std::signal(SIGXFSZ, SIG_IGN);  // writes past the limit fail with EFBIG instead of killing the process
    const rlimit lim{kLimit, kLimit};
    if (setrlimit(RLIMIT_FSIZE, &lim) != 0) _exit(20);
    auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(10));
    engine::RecordRequest req;
    req.options.out_dir = dir;
    req.options.wait_when_full = true;
    req.options.min_free_bytes = 0;
    auto sum = engine::record(*dev, req);
    _exit(sum.ok() ? 10 : sum.error().code == "record.write" ? 0 : 11);
  }
  int status = 0;
  ASSERT_EQ(waitpid(pid, &status, 0), pid);
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_EQ(WEXITSTATUS(status), 0) << "10: the recording did not fail; 11: another error; 20: setrlimit";
  const Json m = Json::parse(slurp(dir / "capture.json"));
  EXPECT_EQ(m["state"], "failed");
  EXPECT_FALSE(m["error"].get<std::string>().empty());
  std::size_t errors = 0, stopped = 0;
  for (const auto& s : m["streams"]) {
    errors += s["write_errors"].get<std::size_t>();
    stopped += s["dropped_stopped"].get<std::size_t>();
    EXPECT_EQ(s["received"].get<std::size_t>(), s["written"].get<std::size_t>() + s["write_errors"].get<std::size_t>() +
                                                     s["dropped_queue"].get<std::size_t>() + s["dropped_time"].get<std::size_t>() +
                                                     s["dropped_stopped"].get<std::size_t>())
        << s["name"];
  }
  std::printf("write error: %s; write_errors %zu, dropped after the stop %zu\n", m["error"].get<std::string>().c_str(), errors, stopped);
  EXPECT_GE(errors, 1u);
  EXPECT_LE(fs::file_size(dir / "mav0" / "imu0" / "data.csv"), kLimit);
  EXPECT_TRUE(devices::needs_recovery(dir));
  auto rec = devices::recover_recording(dir);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  EXPECT_TRUE(rec.value().ok()) << (rec.value().problems.empty() ? "" : rec.value().problems.front());
  EXPECT_EQ(rec.value().state, "failed");  // the state says why it ended; the counts now match the files
  EXPECT_FALSE(devices::needs_recovery(dir));
  const Json r = Json::parse(slurp(dir / "capture.json"));
  for (const auto& s : r["streams"]) {
    EXPECT_EQ(csv_rows(dir / "mav0" / s["name"].get<std::string>() / "data.csv").size(), s["written"].get<std::size_t>()) << s["name"];
  }
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto d = eng->import_dataset(asl_import(dir));
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_EQ(d.value().metadata["capture_state"], "failed");
}

// The disk may stand still for seconds (a sync behind another program's writes). IMU samples are small: none may be lost
// to that, also not when the pictures that wait have used up their share of the memory. Found in a 100 min recording on a
// busy PC: 2329 of 1.2 million samples dropped, because only 256 samples could wait.
TEST_F(Devices, ADiskThatStandsStillCostsNoImuSamples) {
  auto rig = devices::make_mock_device(devices::mock_camera_imu_rig(1));
  std::atomic<bool> still{false}, reached{false};
  devices::RecordOptions o;
  o.out_dir = base_ / "rec";
  o.flush_interval_s = 0.05;
  o.max_queue_bytes = 20 * 64 * 48;
  o.free_space = [&](const fs::path&) -> std::uint64_t {
    for (reached = still.load(); still; ) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return 8ull << 30;
  };
  auto rec = devices::Recorder::create(*rig, o);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  std::int64_t t = 1'000'000'000;
  const auto imu = [&] {
    devices::ImuSample s;
    s.stream = "imu0", s.stamp.host_ns = t += 5'000'000;
    rec.value()->imu(s);
  };
  still = true;
  std::size_t sent = 0, pictures = 0;
  for (; !reached; ++sent) imu(), std::this_thread::sleep_for(std::chrono::milliseconds(1));
  for (; sent < 6000; ++sent) {  // 30 s at 200 Hz
    imu();
    if (sent % 10) continue;
    devices::ImageSample im;
    im.stream = "cam0", im.width = 64, im.height = 48, im.encoding = "mono8";
    im.data.assign(64 * 48, 7), im.stamp.host_ns = t;
    rec.value()->image(std::move(im)), ++pictures;
  }
  still = false;
  const auto sum = rec.value()->finish();
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  const auto& i = sum.value().streams.at("imu0");
  EXPECT_EQ(i.received, sent);
  EXPECT_EQ(i.written, sent) << i.dropped_queue << " dropped";
  const auto& c = sum.value().streams.at("cam0");
  EXPECT_EQ(c.received, pictures);
  EXPECT_GT(c.dropped_queue, 0u) << "the memory for pictures stays bounded";
  EXPECT_EQ(c.written + c.dropped_queue, pictures);
}

TEST_F(Devices, TheFreeSpaceGuardRefusesToStartAndStopsCleanly) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(30));
  devices::RecordOptions low;
  low.out_dir = base_ / "refused";
  low.free_space = [](const fs::path&) -> std::uint64_t { return 100ull << 20; };
  auto refused = devices::Recorder::create(*dev, low);
  ASSERT_FALSE(refused.ok());
  EXPECT_EQ(refused.error().code, "record.space");

  // The disk "fills" as the recording grows (free space falls below the limit once 200 kB of IMU rows are on it):
  // the recording stops on the guard, not on a write error, and what it wrote is consistent.
  auto longer = devices::make_mock_device(devices::mock_camera_imu_rig(120));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.wait_when_full = true;
  req.options.flush_interval_s = 0.05;
  req.options.free_space = [](const fs::path& out) -> std::uint64_t {
    std::error_code ec;
    const auto used = fs::file_size(out / "mav0" / "imu0" / "data.csv", ec);
    return !ec && used > 200'000 ? (512ull << 20) : (8ull << 30);
  };
  auto sum = engine::record(*longer, req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().state, "stopped");
  EXPECT_NE(sum.value().stop_reason.find("free space"), std::string::npos) << sum.value().stop_reason;
  const auto& imu = sum.value().streams.at("imu0");
  std::printf("free-space guard: stopped after %zu of 24000 IMU samples (%s)\n", imu.written, sum.value().stop_reason.c_str());
  EXPECT_LT(imu.written, 24000u);
  EXPECT_EQ(imu.write_errors, 0u);
  const Json m = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(m["state"], "stopped");
  auto c = devices::check_recording(base_ / "rec");
  ASSERT_TRUE(c.ok());
  EXPECT_TRUE(c.value().ok()) << (c.value().problems.empty() ? "" : c.value().problems.front());
  EXPECT_FALSE(devices::needs_recovery(base_ / "rec"));
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto d = eng->import_dataset(asl_import(base_ / "rec"));
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_EQ(d.value().metadata["capture_state"], "stopped");
}

TEST_F(Devices, AnImageThatCannotBeWrittenStopsTheRecordingInOrder) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(1));
  devices::RecordOptions o;
  o.out_dir = base_ / "rec";
  o.wait_when_full = true;
  o.min_free_bytes = 0;
  o.encoder_threads = 3;
  auto rec = devices::Recorder::create(*dev, o);
  ASSERT_TRUE(rec.ok());
  cv::Mat px(48, 64, CV_8UC1, cv::Scalar(100));
  for (int i = 0; i < 30; ++i) {
    devices::ImageSample im{"cam0", {1'000'000'000LL + i * 50'000'000LL, std::nullopt}, "mono8", 64, 48, {}};
    im.data.assign(px.data, px.data + px.total());
    if (i == 12) im.data.resize(10);  // a frame of the wrong size: its file cannot be written
    rec.value()->image(std::move(im));
  }
  auto sum = rec.value()->finish();
  ASSERT_FALSE(sum.ok());
  EXPECT_EQ(sum.error().code, "record.write");
  const Json m = Json::parse(slurp(base_ / "rec" / "capture.json"));
  EXPECT_EQ(m["state"], "failed");
  const auto& cam = m["streams"][0];
  EXPECT_EQ(cam["name"], "cam0");
  EXPECT_EQ(cam["written"], 12);  // the rows before the failed frame, in order; nothing after it
  EXPECT_EQ(cam["write_errors"], 1);
  EXPECT_EQ(cam["dropped_stopped"], 17);
  const auto rows = csv_rows(base_ / "rec" / "mav0" / "cam0" / "data.csv");
  ASSERT_EQ(rows.size(), 12u);
  // Host receive base (anchored to UTC): the frames keep their 50 ms spacing and their order.
  for (std::size_t i = 1; i < rows.size(); ++i) EXPECT_EQ(std::stoll(rows[i][0]) - std::stoll(rows[i - 1][0]), 50'000'000LL);
}

TEST_F(Devices, AnUnreadableManifestIsNotImported) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(1));
  engine::RecordRequest req;
  req.options.out_dir = base_ / "rec";
  req.options.wait_when_full = true;
  req.options.min_free_bytes = 0;
  ASSERT_TRUE(engine::record(*dev, req).ok());
  const std::string text = slurp(base_ / "rec" / "capture.json");
  std::ofstream(base_ / "rec" / "capture.json") << text.substr(0, text.size() / 2);  // cut
  EXPECT_EQ(devices::capture_state(base_ / "rec"), "unreadable");
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto d = eng->import_dataset(asl_import(base_ / "rec"));
  ASSERT_FALSE(d.ok());
  EXPECT_EQ(d.error().code, "dataset.capture");
  EXPECT_FALSE(devices::check_recording(base_ / "rec").ok());
}

// ---- pixel formats: frames are kept as the sensor gave them and converted when read

devices::RecordOptions quick_options(const fs::path& out) {
  devices::RecordOptions o;
  o.out_dir = out;
  o.wait_when_full = true;
  o.min_free_bytes = 0;
  return o;
}

TEST_F(Devices, RawFramesAreKeptUnchangedAndStateTheirFormat) {
  for (const char* format : {"bayer_bggr8", "bayer_rggb12", "mono12", "mono8", "bgr8"}) {
    const fs::path out = base_ / ("rec_" + std::string(format));
    auto mo = devices::mock_camera_imu_rig(1, format);
    mo.streams[0].desc.source_pixel_format = "TestFormat";
    auto dev = devices::make_mock_device(mo);
    engine::RecordRequest req;
    req.options = quick_options(out);
    auto sum = engine::record(*dev, req);
    ASSERT_TRUE(sum.ok()) << sum.error().to_string();
    ASSERT_EQ(sum.value().state, "complete") << format;
    const auto m = Json::parse(slurp(out / "capture.json"));
    EXPECT_EQ(m["streams"][0]["pixel_format"], format);
    EXPECT_EQ(m["streams"][0]["source_pixel_format"], "TestFormat");
    EXPECT_FALSE(m["streams"][1].contains("pixel_format")) << "an IMU has none";
    EXPECT_TRUE(devices::check_recording(out).value().ok());
    // The file holds the mosaic itself: in a bright square a pixel has its own filter's value, not an interpolated one.
    auto r = data::open_reader("euroc_asl", out);
    ASSERT_TRUE(r.ok()) << r.error().to_string();
    const auto first = r.value()->image_frames("cam0").value().front().path;
    const auto f = data::parse_pixel_format(format).value();
    const cv::Mat stored = cv::imread(first.string(), cv::IMREAD_UNCHANGED);
    ASSERT_EQ(stored.channels(), f.channels) << format;
    ASSERT_EQ(stored.depth(), f.bits > 8 ? CV_16U : CV_8U) << format;
    if (!f.bayer.empty()) {  // square x 16..31, y 0..15 is bright at t = 0
      for (int k = 0; k < 4; ++k) {
        const char c = f.bayer[static_cast<std::size_t>(k)];
        const int want = (c == 'b' ? 60 : c == 'g' ? 140 : 220) << (f.bits - 8);
        const int got = f.bits > 8 ? stored.at<std::uint16_t>(4 + k / 2, 20 + k % 2) : stored.at<std::uint8_t>(4 + k / 2, 20 + k % 2);
        EXPECT_EQ(got, want) << format << " site " << k;
      }
    }
    if (f.channels == 3 || !f.bayer.empty()) EXPECT_EQ(data::read_bgr(first).at<cv::Vec3b>(8, 24), cv::Vec3b(60, 140, 220)) << format;
    if (f.bayer.empty() && f.channels == 1) EXPECT_EQ(data::read_gray(first).at<std::uint8_t>(8, 24), 220) << format;
  }
}

TEST_F(Devices, AReplayedRawRecordingStaysOne) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(1, "bayer_grbg8"));
  engine::RecordRequest req;
  req.options = quick_options(base_ / "a");
  ASSERT_TRUE(engine::record(*dev, req).ok());
  auto replay = devices::make_replay_device(base_ / "a", "euroc_asl");
  ASSERT_TRUE(replay.ok()) << replay.error().to_string();
  EXPECT_EQ(replay.value()->streams().at(0).pixel_format, "bayer_grbg8");
  req.options = quick_options(base_ / "b");
  ASSERT_TRUE(engine::record(*replay.value(), req).ok());
  EXPECT_EQ(Json::parse(slurp(base_ / "b" / "capture.json"))["streams"][0]["pixel_format"], "bayer_grbg8");
  const auto fa = data::open_reader("euroc_asl", base_ / "a").value()->image_frames("cam0").value();
  const auto fb = data::open_reader("euroc_asl", base_ / "b").value()->image_frames("cam0").value();
  ASSERT_EQ(fa.size(), fb.size());
  for (std::size_t i = 0; i < fa.size(); ++i) EXPECT_EQ(slurp(fa[i].path), slurp(fb[i].path));
  // Imported, the dataset record says what the pixels are.
  auto eng = engine::Engine::create_workspace(base_ / "ws", "rec", model::WorkspaceKind::Project).value();
  auto d = eng->import_dataset(asl_import(base_ / "b"));
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  EXPECT_NE(d.value().metadata.dump().find("bayer_grbg8"), std::string::npos);
}

TEST_F(Devices, AFrameThatIsNotInItsStreamsFormatStopsTheRecording) {
  struct Case {
    std::string stated, sent;
    bool ok;
  };
  const std::vector<Case> cases = {{"bayer_bggr8", "bayer_bggr8", true}, {"bayer_bggr8", "bayer_rggb8", false}, {"bayer_bggr8", "mono8", false},
                                   {"bayer_bggr8", "bgr8", false},       {"", "bayer_bggr8", false},            {"", "mono12", false},
                                   {"", "mono8", true},                  {"mono8", "mono8", true},              {"", "nv12", false}};
  int k = 0;
  for (const auto& c : cases) {
    devices::MockOptions mo;
    devices::MockStream cam;
    cam.desc = {"cam0", "images", 20, "", c.stated};
    mo.streams = {cam};
    auto dev = devices::make_mock_device(mo);
    const fs::path out = base_ / ("fmt" + std::to_string(k++));
    auto rec = devices::Recorder::create(*dev, quick_options(out));
    ASSERT_TRUE(rec.ok()) << rec.error().to_string();
    const auto f = data::parse_pixel_format(c.sent);
    devices::ImageSample im{"cam0", {1'000'000'000, std::nullopt}, c.sent, 32, 16, {}};
    im.data.assign(static_cast<std::size_t>(32 * 16) * static_cast<std::size_t>(f ? f->channels * f->bytes_per_value() : 1), 100);
    rec.value()->image(std::move(im));
    auto sum = rec.value()->finish();
    EXPECT_EQ(sum.ok(), c.ok) << c.stated << " <- " << c.sent;
    EXPECT_EQ(Json::parse(slurp(out / "capture.json"))["state"], c.ok ? "complete" : "failed") << c.stated << " <- " << c.sent;
  }
  // An encoded file that cannot be a mosaic (a colour PNG) is refused by its header.
  devices::MockOptions mo;
  devices::MockStream cam;
  cam.desc = {"cam0", "images", 20, "", "bayer_bggr8"};
  mo.streams = {cam};
  auto dev = devices::make_mock_device(mo);
  auto rec = devices::Recorder::create(*dev, quick_options(base_ / "png"));
  ASSERT_TRUE(rec.ok());
  std::vector<std::uint8_t> png;
  cv::imencode(".png", cv::Mat(16, 32, CV_8UC3, cv::Scalar(1, 2, 3)), png);
  rec.value()->image({"cam0", {1'000'000'000, std::nullopt}, "png", 0, 0, png});
  EXPECT_FALSE(rec.value()->finish().ok());
}

TEST_F(Devices, AMosaicWhoseFormatStatementIsLostIsNotReadAsGray) {
  auto dev = devices::make_mock_device(devices::mock_camera_imu_rig(1, "bayer_bggr8"));
  engine::RecordRequest req;
  req.options = quick_options(base_ / "r");
  ASSERT_TRUE(engine::record(*dev, req).ok());
  const fs::path yaml = base_ / "r" / "mav0" / "cam0" / "sensor.yaml";
  const std::string text = slurp(yaml);
  for (const std::string& changed : {std::string(), std::string("sensor_type: camera\npixel_format: mono8\n"), std::string("{broken")}) {
    if (changed.empty()) fs::remove(yaml);
    else std::ofstream(yaml) << changed;
    auto r = data::open_reader("euroc_asl", base_ / "r");
    ASSERT_FALSE(r.ok()) << changed;
    EXPECT_EQ(r.error().code, "data.pixel_format");
    EXPECT_FALSE(devices::check_recording(base_ / "r").value().ok());
  }
  std::ofstream(yaml) << text;
  EXPECT_TRUE(data::open_reader("euroc_asl", base_ / "r").ok());
  // Manifests: version 2 (no pixel format) is still read; a later version than this build knows is not.
  const fs::path manifest = base_ / "r" / "capture.json";
  auto m = Json::parse(slurp(manifest));
  m["schema"] = "mscal.capture/2";
  for (auto& s : m["streams"]) s.erase("pixel_format");
  std::ofstream(manifest) << m.dump();
  EXPECT_EQ(devices::capture_state(base_ / "r"), "complete");
  EXPECT_TRUE(data::open_reader("euroc_asl", base_ / "r").ok());
  m["schema"] = "mscal.capture/3";  // before lost_transport
  for (auto& s : m["streams"]) s.erase("lost_transport");
  std::ofstream(manifest) << m.dump();
  EXPECT_EQ(devices::capture_state(base_ / "r"), "complete");
  for (const char* now : {"mscal.capture/4", "mscal.capture/5", "mscal.capture/6"}) {  // before missing_by_stamps, with it, and with a camera's report
    m["schema"] = now;
    std::ofstream(manifest) << m.dump();
    EXPECT_EQ(devices::capture_state(base_ / "r"), "complete") << now;
  }
  m["schema"] = "mscal.capture/7";
  std::ofstream(manifest) << m.dump();
  EXPECT_EQ(devices::capture_state(base_ / "r"), "unreadable");
}

}  // namespace
}  // namespace mscal

// ROS 2 topic source (ADR-0008) without hardware: parsing serialised messages, the gate, a fake listener process,
// and, where ROS 2 is installed, the real listener against a fake driver on a separate ROS domain of this machine.
// The open hardware policies here are values in memory; no policy file is read or written.

#include <gtest/gtest.h>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include "mscal/core/ids.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/ros2_device.hpp"
#include "manifest_golden.hpp"
#include "tree_path.hpp"

extern char** environ;

namespace mscal::devices {
namespace {

using Bytes = std::vector<std::uint8_t>;

// Serialises as the ROS 2 middleware does (little endian CDR).
struct Writer {
  Bytes out{0, 1, 0, 0};
  template <typename T>
  void put(T v) {
    while ((out.size() - 4) % sizeof(T)) out.push_back(0xCC);  // padding has no defined value
    const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
    out.insert(out.end(), p, p + sizeof(T));
  }
  void text(const std::string& s) {
    put<std::uint32_t>(static_cast<std::uint32_t>(s.size() + 1));
    out.insert(out.end(), s.begin(), s.end());
    out.push_back(0);
  }
  void header(std::int32_t s, std::uint32_t ns, const std::string& frame) { put(s), put(ns), text(frame); }
};

Bytes image_message(std::uint32_t w, std::uint32_t h, const std::string& encoding, std::uint32_t step, const Bytes& px,
                    const std::string& frame = "basler_link") {
  Writer m;
  m.header(100, 5, frame);
  m.put(h), m.put(w), m.text(encoding), m.put<std::uint8_t>(0), m.put(step), m.put<std::uint32_t>(static_cast<std::uint32_t>(px.size()));
  m.out.insert(m.out.end(), px.begin(), px.end());
  return m.out;
}

Bytes imu_message(double k, std::int32_t s = 7) {
  Writer m;
  m.header(s, 9, "imu");
  for (int i = 0; i < 13; ++i) m.put(-1.0);
  for (int i = 0; i < 3; ++i) m.put(k + i);
  for (int i = 0; i < 9; ++i) m.put(-2.0);
  for (int i = 0; i < 3; ++i) m.put(10 * k + i);
  for (int i = 0; i < 9; ++i) m.put(-3.0);
  return m.out;
}

TEST(Ros2Messages, AreRead) {
  for (const std::string frame : {"", "a", "ab", "abc", "basler_link"}) {  // every alignment after a text
    auto s = ros2::parse_image(image_message(3, 2, "bayer_bggr8", 4, {1, 2, 3, 0, 4, 5, 6, 0}, frame).data(),
                               image_message(3, 2, "bayer_bggr8", 4, {1, 2, 3, 0, 4, 5, 6, 0}, frame).size());
    ASSERT_TRUE(s.ok()) << s.error().to_string();
    EXPECT_EQ(s.value().width, 3);
    EXPECT_EQ(s.value().height, 2);
    EXPECT_EQ(s.value().encoding, "bayer_bggr8");
    EXPECT_EQ(s.value().data, (Bytes{1, 2, 3, 4, 5, 6}));  // without the row padding
    EXPECT_EQ(s.value().stamp.device_ns, 100'000'000'005);
  }
  const Bytes m = imu_message(0.5);
  auto i = ros2::parse_imu(m.data(), m.size());
  ASSERT_TRUE(i.ok());
  EXPECT_EQ(i.value().gyro, (std::array<double, 3>{0.5, 1.5, 2.5}));
  EXPECT_EQ(i.value().accel, (std::array<double, 3>{5, 6, 7}));
  EXPECT_EQ(i.value().stamp.device_ns, 7'000'000'009);
}

TEST(Ros2Messages, DamagedOnesAreRefused) {
  const Bytes image = image_message(3, 2, "mono8", 3, {1, 2, 3, 4, 5, 6}), imu = imu_message(1);
  for (std::size_t n = 0; n < image.size(); ++n) EXPECT_FALSE(ros2::parse_image(image.data(), n).ok()) << n;
  for (std::size_t n = 0; n < imu.size(); ++n) EXPECT_FALSE(ros2::parse_imu(imu.data(), n).ok()) << n;
  for (const auto& m : {image_message(3, 2, "mono8", 2, {1, 2, 3, 4, 5, 6}), image_message(3, 3, "mono8", 3, {1, 2, 3, 4, 5, 6}),
                        image_message(0, 2, "mono8", 3, {}), image_message(2, 1, "32FC1", 8, Bytes(8)),
                        image_message(4000000000u, 4000000000u, "mono8", 4000000000u, {1})}) {
    EXPECT_FALSE(ros2::parse_image(m.data(), m.size()).ok());
  }
}

struct Sink final : StreamSink {
  std::mutex mu;
  std::vector<ImageSample> images;
  std::vector<ImuSample> imus;
  std::map<std::string, std::size_t> losses;
  void lost(const std::string& stream, std::size_t total) override { std::lock_guard<std::mutex> l(mu); losses[stream] = total; }
  void image(ImageSample s) override { std::lock_guard<std::mutex> l(mu); images.push_back(std::move(s)); }
  void imu(ImuSample s) override { std::lock_guard<std::mutex> l(mu); imus.push_back(std::move(s)); }
  void cloud(CloudSample) override {}
  std::size_t n_images() { std::lock_guard<std::mutex> l(mu); return images.size(); }
  std::size_t n_imus() { std::lock_guard<std::mutex> l(mu); return imus.size(); }
};

class Ros2 : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / ("mscal_ros2_" + new_id("t"));
    fs::create_directories(dir_);
    open_.hardware_enabled = true;
    open_.source = "test";
    options_.camera_topic = "/cam", options_.imu_topic = "/imu";
    options_.open_timeout_s = 10;
  }
  void TearDown() override { fs::remove_all(dir_); }
  // A listener that passes what is in <dir>/images and <dir>/imu, then runs `then`.
  void fake(const std::string& then) {
    std::ofstream(dir_ / "helper.sh") << "cat '" << dir_.string() << "'/$2\n" << then << "\n";
    options_.helper = {"/bin/sh", (dir_ / "helper.sh").string()};
  }
  void put(const std::string& kind, const std::vector<std::pair<std::int64_t, Bytes>>& messages) {
    std::ofstream f(dir_ / kind, std::ios::binary);
    for (const auto& [t, m] : messages) {
      const std::uint32_t version = 1;
      const std::uint64_t n = m.size();
      f.write("MSR2", 4);
      f.write(reinterpret_cast<const char*>(&version), 4), f.write(reinterpret_cast<const char*>(&t), 8), f.write(reinterpret_cast<const char*>(&n), 8);
      f.write(reinterpret_cast<const char*>(m.data()), static_cast<std::streamsize>(n));
    }
  }
  fs::path dir_;
  HardwarePolicy open_;
  ros2::Options options_;
};

TEST_F(Ros2, NothingStartsWhileTheGateIsClosed) {
  fake("sleep 30");
  const auto before = ros2::helpers_started();
  auto d = ros2::make_device(options_, HardwarePolicy{});
  ASSERT_FALSE(d.ok());
  EXPECT_EQ(d.error().code, "device.gate.hardware");
  auto g = open_hardware("ros2", ros2::to_selector(options_), HardwarePolicy{});
  ASSERT_FALSE(g.ok());
  EXPECT_EQ(g.error().code.rfind("device.gate", 0), 0u);
  EXPECT_EQ(ros2::helpers_started(), before);
}

TEST_F(Ros2, TheSelectorKeepsTheOptions) {
  options_.domain_id = 10, options_.localhost_only = false;
  const auto o = ros2::from_selector(ros2::to_selector(options_));
  ASSERT_TRUE(o.ok());
  EXPECT_EQ(o.value().camera_topic, "/cam");
  EXPECT_EQ(o.value().imu_topic, "/imu");
  EXPECT_EQ(o.value().domain_id, 10);
  EXPECT_FALSE(o.value().localhost_only);
  EXPECT_FALSE(ros2::from_selector("not json").ok());
}

TEST_F(Ros2, MessagesReachTheSinkAndStopEndsTheListeners) {
  const Bytes px{1, 2, 3, 4, 5, 6};
  put("images", {{1000, image_message(3, 2, "bayer_bggr8", 3, px)}});
  put("imu", {{1001, imu_message(1)}});
  // Whatever comes before start() is not delivered; what comes after it is.
  fake("while [ ! -e '" + (dir_ / "go").string() + "' ]; do sleep 0.02; done; cat '" + dir_.string() + "'/$2; echo $$ > '" + dir_.string() +
       "'/pid.$2; sleep 30");
  auto d = ros2::make_device(options_, open_);
  ASSERT_TRUE(d.ok());
  auto& dev = *d.value();
  ASSERT_TRUE(dev.open().ok());
  const auto streams = dev.streams();
  ASSERT_EQ(streams.size(), 2u);
  EXPECT_EQ(streams[0].pixel_format, "bayer_bggr8");
  EXPECT_EQ(streams[0].device_clock, "unknown");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  Sink sink;
  ASSERT_TRUE(dev.start(sink).ok());
  EXPECT_EQ(sink.n_images() + sink.n_imus(), 0u);
  std::ofstream(dir_ / "go") << "1";
  for (int i = 0; i < 300 && (sink.n_images() < 1 || sink.n_imus() < 1 || !fs::exists(dir_ / "pid.imu") || !fs::exists(dir_ / "pid.images")); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sink.n_images(), 1u);
  ASSERT_EQ(sink.n_imus(), 1u);
  EXPECT_EQ(sink.images[0].stream, "cam0");
  EXPECT_EQ(sink.images[0].stamp.host_ns, 1000);
  EXPECT_EQ(sink.images[0].data, px);
  EXPECT_EQ(sink.imus[0].stamp.host_ns, 1001);
  EXPECT_FALSE(dev.wait_finished(0.05));
  const auto t0 = std::chrono::steady_clock::now();
  dev.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::seconds(3));
  for (const char* f : {"pid.imu", "pid.images"}) {
    int pid = 0;
    std::ifstream(dir_ / f) >> pid;
    ASSERT_GT(pid, 0);
    EXPECT_NE(kill(pid, 0), 0) << "the listener still runs";
  }
}

TEST_F(Ros2, OpenSaysWhatIsMissing) {
  put("images", {{1000, image_message(3, 2, "mono8", 3, {1, 2, 3, 4, 5, 6})}});
  put("imu", {});
  fake("echo 'nothing publishes it' >&2; sleep 30");
  options_.open_timeout_s = 0.5;
  auto s = ros2::make_device(options_, open_).value()->open();
  ASSERT_FALSE(s.ok());
  EXPECT_NE(s.error().message.find("/imu"), std::string::npos) << s.error().message;
  EXPECT_NE(s.error().message.find("nothing publishes it"), std::string::npos) << s.error().message;
  // A listener that ends at once (e.g. ROS is not installed) is reported without waiting.
  options_.open_timeout_s = 30;
  fake("echo \"ModuleNotFoundError: No module named 'rclpy'\" >&2; exit 1");
  put("images", {});
  const auto t0 = std::chrono::steady_clock::now();
  s = ros2::make_device(options_, open_).value()->open();
  ASSERT_FALSE(s.ok());
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::seconds(5));
  EXPECT_NE(s.error().message.find("rclpy"), std::string::npos) << s.error().message;
  // A picture format that cannot be recorded.
  fake("sleep 30");
  put("images", {{1000, image_message(2, 1, "32FC1", 8, Bytes(8))}});
  s = ros2::make_device(options_, open_).value()->open();
  ASSERT_FALSE(s.ok());
  EXPECT_NE(s.error().message.find("32FC1"), std::string::npos) << s.error().message;
}

TEST_F(Ros2, AListenerThatEndsFinishesTheRecording) {
  put("images", {{1000, image_message(3, 2, "mono8", 3, {1, 2, 3, 4, 5, 6})}});
  put("imu", {{1001, imu_message(1)}});
  fake("sleep 0.3; echo gone >&2");
  auto d = std::move(ros2::make_device(options_, open_).value());
  ASSERT_TRUE(d->open().ok());
  Sink sink;
  ASSERT_TRUE(d->start(sink).ok());
  EXPECT_TRUE(d->wait_finished(5));
  EXPECT_NE(d->ended_by_itself().find("ended by itself: gone"), std::string::npos) << d->ended_by_itself();
}

TEST_F(Ros2, TheManifestIsAsBefore) {
  options_.imu_topic.clear();
  put("images", {{1000, image_message(3, 2, "bayer_bggr8", 3, {1, 2, 3, 4, 5, 6})}});
  fake("while [ ! -e '" + (dir_ / "go").string() + "' ]; do sleep 0.02; done; cat '" + dir_.string() + "'/$2; sleep 30");
  auto d = std::move(ros2::make_device(options_, open_).value());
  ASSERT_TRUE(d->open().ok());
  RecordOptions o;
  o.out_dir = dir_ / "rec";
  auto rec = Recorder::create(*d, o);
  ASSERT_TRUE(rec.ok()) << rec.error().to_string();
  ASSERT_TRUE(d->start(*rec.value()).ok());
  std::ofstream(dir_ / "go") << "1";
  const auto pictures = o.out_dir / "mav0" / "cam0" / "data";
  for (int i = 0; i < 1500 && (!fs::exists(pictures) || fs::is_empty(pictures)); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  d->stop();
  const auto sum = rec.value()->finish();
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  ASSERT_EQ(sum.value().streams.at("cam0").written, 1u);
  testing_golden::expect_manifest_as_before(dir_ / "rec", "ros2");
}

// Records of the listener's loss counter: those of the time before start() do not count.
TEST_F(Ros2, WhatTheMiddlewareLostIsReported) {
  const auto lost = [&](const char* file, std::int64_t total) {
    std::ofstream f(dir_ / file, std::ios::binary);
    const std::uint32_t version = 1;
    const std::uint64_t n = 0;
    f.write("LOST", 4);
    f.write(reinterpret_cast<const char*>(&version), 4), f.write(reinterpret_cast<const char*>(&total), 8), f.write(reinterpret_cast<const char*>(&n), 8);
  };
  lost("early", 2), lost("late", 7);
  put("images", {{1000, image_message(3, 2, "mono8", 3, {1, 2, 3, 4, 5, 6})}});
  put("imu", {{1001, imu_message(1)}});
  const std::string dir = "'" + dir_.string() + "'";
  fake("if [ $2 = images ]; then cat " + dir + "/early; while [ ! -e " + dir + "/go ]; do sleep 0.02; done; cat " + dir + "/late; fi; sleep 30");
  auto d = std::move(ros2::make_device(options_, open_).value());
  ASSERT_TRUE(d->open().ok());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  Sink sink;
  ASSERT_TRUE(d->start(sink).ok());
  {
    std::lock_guard<std::mutex> l(sink.mu);
    EXPECT_EQ(sink.losses, (std::map<std::string, std::size_t>{{"cam0", 0}}));  // the IMU's listener said nothing: not known
  }
  std::ofstream(dir_ / "go") << "1";
  for (int i = 0; i < 300; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::lock_guard<std::mutex> l(sink.mu);
    if (sink.losses["cam0"] != 0) break;
  }
  std::lock_guard<std::mutex> l(sink.mu);
  EXPECT_EQ(sink.losses["cam0"], 5u);
}

// The real listener with a stand-in for ROS. Ended by SIGTERM between two waits, rclpy fails on a context that is over: that is an ordinary end.
// The same failure while the context is alive is a fault and must be seen.
TEST_F(Ros2, TheListenerEndsQuietlyWhenItIsToldTo) {
  for (const char* dir : {"rclpy", "sensor_msgs"}) fs::create_directories(dir_ / dir);
  std::ofstream(dir_ / "rclpy" / "__init__.py") << R"(
import os
class Node:
    def __getattr__(self, name):
        return lambda *a, **k: None
def init(args=None): pass
def create_node(name, **k): return Node()
def ok(): return os.environ['ALIVE'] == '1'
def spin(node): raise RuntimeError('failed to initialize wait set')
)";
  std::ofstream(dir_ / "rclpy" / "executors.py") << "class ExternalShutdownException(Exception): pass\n";
  std::ofstream(dir_ / "rclpy" / "qos.py") << "QoSHistoryPolicy = QoSProfile = QoSReliabilityPolicy = None\n";
  std::ofstream(dir_ / "sensor_msgs" / "__init__.py") << "";
  std::ofstream(dir_ / "sensor_msgs" / "msg.py") << "Image = Imu = None\n";
  for (const bool alive : {false, true}) {
    SCOPED_TRACE(alive);
    const std::string err = (dir_ / "err").string();
    const std::string run = std::string("ALIVE=") + (alive ? "1" : "0") + " PYTHONDONTWRITEBYTECODE=1 PYTHONPATH='" + dir_.string() + "' /usr/bin/python3 '" +
                            mscal::testing::tree_path(MSCAL_SOURCE_DIR "/scripts/ros2/mscal_ros2_stream.py") + "' --kind images --topic /cam 2> '" + err + "' > /dev/null";
    EXPECT_EQ(std::system(run.c_str()) == 0, !alive);
    std::ifstream in(err);
    const std::string said((std::istreambuf_iterator<char>(in)), {});
    EXPECT_EQ(said.find("wait set") != std::string::npos, alive) << said;
  }
}

// The real listener and middleware; the driver is a fake one on ROS domain 87, this machine only.
TEST_F(Ros2, TheListenerReceivesFromARunningDriver) {
  std::string setup;
  std::error_code ec;
  for (const auto& e : fs::directory_iterator("/opt/ros", ec)) {
    if (fs::exists(e.path() / "setup.bash")) setup = (e.path() / "setup.bash").string();
  }
  if (setup.empty()) GTEST_SKIP() << "ROS 2 is not installed";
  std::ofstream(dir_ / "driver.py") << R"(
import sys
import rclpy
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
rclpy.init()
n = rclpy.create_node('fake_driver')
pi = n.create_publisher(Image, sys.argv[2], QoSProfile(depth=10) if sys.argv[1] == 'reliable' else qos_profile_sensor_data)
pu = n.create_publisher(Imu, sys.argv[3], qos_profile_sensor_data)
im = Image(); im.header.frame_id = 'basler_link'; im.width, im.height, im.step, im.encoding = 1920, 1200, 1920, 'bayer_bggr8'
im.data = bytes(range(256)) * (1920 * 1200 // 256)
u = Imu(); u.angular_velocity.x = 0.25; u.linear_acceleration.z = 9.81
n.create_timer(0.05, lambda: pi.publish(im))
n.create_timer(0.01, lambda: pu.publish(u))
rclpy.spin(n)
)";
  setenv("ROS_DOMAIN_ID", "87", 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  // Names of its own: the suite of another work tree may run at the same time.
  options_.camera_topic = "/cam_" + std::to_string(getpid()), options_.imu_topic = "/imu_" + std::to_string(getpid());
  // It listens as the driver sends: best effort only loses pieces of large pictures, reliable only hears nothing here.
  for (const std::string sends : {"reliable", "best_effort"}) {
    SCOPED_TRACE(sends);
    std::string script = ". " + setup + "; exec /usr/bin/python3 " + (dir_ / "driver.py").string() + " " + sends + " " + options_.camera_topic + " " +
                         options_.imu_topic;
    char* argv[] = {const_cast<char*>("/bin/bash"), const_cast<char*>("-c"), script.data(), nullptr};
    pid_t driver = -1;
    ASSERT_EQ(posix_spawn(&driver, "/bin/bash", nullptr, nullptr, argv, environ), 0);
    options_.open_timeout_s = 30;
    auto d = std::move(ros2::make_device(options_, open_).value());
    const auto o = d->open();
    EXPECT_TRUE(o.ok()) << (o.ok() ? "" : o.error().message);
    if (o.ok()) {
      EXPECT_EQ(d->settings_snapshot()["reliability"], (Json{{"cam0", sends}, {"imu0", "best_effort"}}));
      Sink sink;
      ASSERT_TRUE(d->start(sink).ok());
      const auto now = std::chrono::steady_clock::now().time_since_epoch();
      for (int i = 0; i < 1500 && (sink.n_images() < 20 || sink.n_imus() < 100); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
      d->stop();
      EXPECT_GE(sink.images.size(), 20u);
      EXPECT_GE(sink.imus.size(), 100u);
      EXPECT_EQ(sink.losses.count("cam0") + sink.losses.count("imu0"), 2u) << "this middleware does not count losses";
      EXPECT_EQ(d->streams()[0].pixel_format, "bayer_bggr8");
      if (!sink.images.empty()) {
        const auto& im = sink.images.back();
        EXPECT_EQ(im.width, 1920);
        EXPECT_EQ(im.height, 1200);
        EXPECT_EQ(im.data.size(), 1920u * 1200u);
        EXPECT_EQ(im.data[255], 255);
        EXPECT_GT(im.stamp.host_ns, std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
      }
      if (!sink.imus.empty()) {
        EXPECT_EQ(sink.imus[0].gyro[0], 0.25);
        EXPECT_EQ(sink.imus[0].accel[2], 9.81);
      }
    }
    kill(driver, SIGTERM);
    waitpid(driver, nullptr, 0);
  }
}

}  // namespace
}  // namespace mscal::devices

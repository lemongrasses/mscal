// A camera read directly (native_camera.hpp), without an SDK and without a camera (synthetic tests): a made-up CameraPort. And
// the second gate file, camera.json, read from a temporary folder. No open policy is given to a build that has a camera
// adapter: that would reach the SDK.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <thread>

#include "manifest_golden.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/devices/gates.hpp"
#include "mscal/devices/native_camera.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/engine/collect.hpp"
#include "mscal/engine/recording.hpp"

namespace mscal::devices {
namespace {

using namespace std::chrono_literals;

struct Script {
  std::map<std::string, std::string> settings{{"PixelFormat", "BayerBG8"}, {"Width", "4"}, {"Height", "2"}, {"ReverseX", "1"}, {"ReverseY", "1"},
                                              {"ExposureAuto", "Continuous"}, {"ExposureTime", "2500"}, {"AutoExposureTimeLowerLimit", "2000"},
                                              {"AutoExposureTimeUpperLimit", "3000"}, {"TriggerSelector", "FrameStart"}, {"TriggerMode", "Off"},
                                              {"ResultingFrameRate", "20"}};
  std::map<std::string, std::string> settings_at_end;  // what changed until then
  std::string transport = "BaslerGigE";
  std::deque<std::function<Result<CameraPort::Next>(PortPicture&, std::string&)>> answers;  // afterwards: nothing comes
  bool stopped = false, asked_after_stop = false;
};

class FakePort final : public CameraPort {
 public:
  explicit FakePort(Script& s) : s_(s) {}
  Status open() override { return ok_status(); }
  DeviceIdentity identity() const override { return {"pylon", "Basler", "made up", "40001234", "1", s_.transport}; }
  std::string read(const std::string& name) override {
    if (s_.answers.empty() && started_ && s_.settings_at_end.count(name)) return s_.settings_at_end[name];
    const auto it = s_.settings.find(name);
    return it == s_.settings.end() ? "" : it->second;
  }
  Status start() override { return started_ = true, ok_status(); }
  Result<Next> next(int timeout_ms, PortPicture& out, std::string& why) override {
    if (s_.answers.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(std::min(timeout_ms, 5)));
      return Next::Nothing;
    }
    auto f = s_.answers.front();
    s_.answers.pop_front();
    return f(out, why);
  }
  bool to_bgr(std::vector<std::uint8_t>& out) override { return out.assign(4 * 2 * 3, 9), true; }
  Json statistics() override { return s_.asked_after_stop |= s_.stopped, Json{{"Statistic_Buffer_Underrun_Count", "3"}}; }
  void stop() override { s_.stopped = true; }

 private:
  Script& s_;
  bool started_ = false;
};

const std::vector<std::uint8_t> kPixels{1, 2, 3, 4, 5, 6, 7, 8};

auto picture(std::uint64_t number, std::uint64_t ticks, const std::string& format = "BayerBG8") {
  return [=](PortPicture& p, std::string&) -> Result<CameraPort::Next> {
    p.ok = true, p.number = number, p.ticks = ticks, p.width = 4, p.height = 2, p.format = format, p.data = kPixels.data(), p.bytes = kPixels.size();
    return CameraPort::Next::Picture;
  };
}

struct Sink final : StreamSink {
  std::mutex mu;
  std::vector<ImageSample> images;
  std::vector<std::size_t> losses;
  void image(ImageSample s) override { std::lock_guard<std::mutex> l(mu); images.push_back(std::move(s)); }
  void imu(ImuSample) override {}
  void cloud(CloudSample) override {}
  void lost(const std::string&, std::size_t total) override { std::lock_guard<std::mutex> l(mu); losses.push_back(total); }
};

NativeCameraOptions quick() {
  NativeCameraOptions o;
  o.no_picture_s = 0.5, o.silence_s = 0.5, o.errors_in_a_row = 3, o.error_pause_s = 0.001;
  return o;
}

TEST(NativeCamera, TicksBecomeNanoseconds) {
  EXPECT_EQ(ticks_to_ns(125'000'000, 125'000'000), 1'000'000'000);
  EXPECT_EQ(ticks_to_ns(7, 125'000'000), 56);
  EXPECT_EQ(ticks_to_ns(1'798'116'144'402'694'278ull, 1'000'000'000), 1'798'116'144'402'694'278);  // UTC to the nanosecond
  EXPECT_FALSE(ticks_to_ns(0, 1'000'000'000));  // a camera without a clock
  EXPECT_FALSE(ticks_to_ns(5, 0));
  EXPECT_FALSE(ticks_to_ns(UINT64_MAX, 1'000'000'000));
}

TEST(NativeCamera, MissingPicturesAreToldFromTheirNumbers) {
  PictureNumbers gige(true);
  EXPECT_FALSE(gige.any());
  for (const std::uint64_t n : {1u, 2u, 5u, 6u}) gige.add(n);
  EXPECT_EQ(gige.missing(), 2u);
  PictureNumbers wrap(true);
  for (const std::uint64_t n : {65533u, 65534u, 2u, 3u}) wrap.add(n);  // 65535 and 1 are missing; there is no 0
  EXPECT_EQ(wrap.missing(), 2u);
  EXPECT_EQ(wrap.breaks(), 0u);
  PictureNumbers whole(true);
  whole.add(65535), whole.add(1);
  EXPECT_EQ(whole.missing(), 0u);
  PictureNumbers usb(false);  // counts from 0 and never wraps: going back is a break
  for (const std::uint64_t n : {0u, 1u, 65534u, 1u, 3u}) usb.add(n);
  EXPECT_EQ(usb.missing(), 65532u + 1u);
  EXPECT_EQ(usb.breaks(), 1u);
  PictureNumbers again(true);  // a camera that started again in the middle of the range
  again.add(1000), again.add(1);
  EXPECT_EQ(again.missing(), 0u);
  EXPECT_EQ(again.breaks(), 1u);
}

TEST(NativeCamera, PicturesArriveAsTheSensorGaveThem) {
  Script s;
  s.settings["GevTimestampTickFrequency"] = "125000000";
  s.answers = {picture(1, 1000), [](PortPicture& p, std::string&) -> Result<CameraPort::Next> {
                 p.error = "incompletely grabbed (code 1)", p.number = 2;
                 return CameraPort::Next::Picture;
               },
               picture(5, 2000), picture(6, 3000, "BayerBG12Packed"), picture(7, 4000)};
  auto d = make_native_camera(std::make_unique<FakePort>(s), quick());
  ASSERT_TRUE(d->open().ok());
  const auto st = d->streams();
  ASSERT_EQ(st.size(), 1u);
  EXPECT_EQ(st[0].pixel_format, "bayer_bggr8");
  EXPECT_EQ(st[0].source_pixel_format, "BayerBG8");
  EXPECT_EQ(st[0].nominal_rate_hz, 20);
  EXPECT_NE(st[0].device_clock.find("unconfirmed"), std::string::npos);
  ASSERT_TRUE(d->end_report().has_value());  // it will give one, and has not yet
  EXPECT_TRUE(d->end_report()->is_null());
  Sink sink;
  ASSERT_TRUE(d->start(sink).ok());
  ASSERT_TRUE(d->wait_finished(5));  // the script is over: no picture any more
  EXPECT_NE(d->ended_by_itself().find("any more"), std::string::npos) << d->ended_by_itself();
  d->stop();
  ASSERT_EQ(sink.images.size(), 3u);
  EXPECT_EQ(sink.images[0].data, kPixels);
  EXPECT_EQ(sink.images[0].encoding, "bayer_bggr8");
  EXPECT_EQ(sink.images[0].stamp.device_ns, 8000);
  EXPECT_EQ(sink.images[1].stamp.device_ns, 16000);
  EXPECT_EQ(sink.losses, (std::vector<std::size_t>{0, 2}));  // 3 and 4; the failed one has its number
  const Json r = *d->end_report();
  EXPECT_EQ(r["delivered"], 3);
  EXPECT_EQ(r["failed"], 1);
  EXPECT_EQ(r["not_copied"], 1);  // too short for its format
  EXPECT_EQ(r["picture_numbers"]["missing"], 2);
  EXPECT_EQ(r["errors"].size(), 2u);
  EXPECT_EQ(r["stamp"]["ticks_per_s"], 125'000'000);
  EXPECT_EQ(r["stamp"]["ticks_per_s_from"], "camera");
  EXPECT_EQ(r["stamp"]["first_ticks"], 1000);
  EXPECT_EQ(r["sdk_statistics"]["Statistic_Buffer_Underrun_Count"], "3");
  EXPECT_FALSE(s.asked_after_stop);
  EXPECT_GT(r["last_picture_before_stop_s"].get<double>(), 0.1);  // what is missing at the very end is in no count
}

TEST(NativeCamera, WithoutNumbersTheLossIsNotKnown) {
  Script s;
  s.answers = {[](PortPicture& p, std::string& why) {
    auto r = picture(0, 0)(p, why);
    p.number.reset();
    return r;
  }};
  auto d = make_native_camera(std::make_unique<FakePort>(s), quick());
  ASSERT_TRUE(d->open().ok());
  Sink sink;
  ASSERT_TRUE(d->start(sink).ok());
  ASSERT_TRUE(d->wait_finished(5));
  d->stop();
  ASSERT_EQ(sink.images.size(), 1u);
  EXPECT_FALSE(sink.images[0].stamp.device_ns.has_value());
  EXPECT_TRUE(sink.losses.empty());
  EXPECT_TRUE((*d->end_report())["picture_numbers"]["missing"].is_null());
}

std::string why_it_ends(Script& s) {
  auto d = make_native_camera(std::make_unique<FakePort>(s), quick());
  if (!d->open().ok()) return "not open";
  Sink sink;
  if (!d->start(sink).ok()) return "not started";
  if (!d->wait_finished(5)) return "goes on";
  d->stop();
  return d->ended_by_itself();
}

TEST(NativeCamera, ACameraThatStopsEndsTheRecordingAndSaysWhy) {
  Script waits;
  waits.settings["TriggerMode"] = "On", waits.settings["TriggerSource"] = "Software";
  EXPECT_NE(why_it_ends(waits).find("waits for a trigger (FrameStart, source Software)"), std::string::npos);
  Script silent;
  EXPECT_NE(why_it_ends(silent).find("sent no picture"), std::string::npos);
  Script gone;
  gone.answers = {picture(1, 1), [](PortPicture&, std::string& why) -> Result<CameraPort::Next> { return why = "cable", CameraPort::Next::Gone; }};
  EXPECT_EQ(why_it_ends(gone), "the camera is gone: cable");
  Script broken;
  for (int i = 0; i < 3; ++i) broken.answers.push_back([](PortPicture&, std::string&) -> Result<CameraPort::Next> { return make_error("x", "no access"); });
  EXPECT_NE(why_it_ends(broken).find("no access"), std::string::npos);
  Script failed;
  failed.answers = {[](PortPicture& p, std::string&) -> Result<CameraPort::Next> { return p.error = "packets lost", CameraPort::Next::Picture; }};
  EXPECT_NE(why_it_ends(failed).find("packets lost"), std::string::npos);
}

TEST(NativeCamera, ACameraSetToSendOnePictureIsRefused) {  // found with the SDK's emulated camera, whose default it is
  for (const std::string mode : {"SingleFrame", "Continuous", ""}) {
    Script s;
    if (!mode.empty()) s.settings["AcquisitionMode"] = mode;
    const auto opened = make_native_camera(std::make_unique<FakePort>(s), quick())->open();
    if (mode == "SingleFrame") {
      ASSERT_FALSE(opened.ok());
      EXPECT_EQ(opened.error().code, "device.settings");
      EXPECT_NE(opened.error().message.find("AcquisitionMode SingleFrame"), std::string::npos) << opened.error().message;
    } else {
      EXPECT_TRUE(opened.ok()) << mode;  // also when the camera does not say
    }
  }
}

TEST(NativeCamera, ItCanBeStoppedAtAnyTime) {
  Script s;
  auto o = quick();
  o.no_picture_s = 60;
  auto d = make_native_camera(std::make_unique<FakePort>(s), o);
  Sink sink;
  EXPECT_FALSE(d->start(sink).ok());  // not open
  ASSERT_TRUE(d->open().ok());
  d->stop();
  ASSERT_TRUE(d->start(sink).ok());
  EXPECT_FALSE(d->wait_finished(0.02));
  const auto t0 = std::chrono::steady_clock::now();
  d->stop();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 2s);
  EXPECT_TRUE(s.stopped);
  EXPECT_EQ(d->ended_by_itself(), "");
}

TEST(NativeCamera, TheFirstLinesShowWhatDecidesHowPicturesLook) {
  Script s;
  Json j = Json::object();
  for (const auto& [k, v] : s.settings) j[k] = v;
  const auto lines = camera_settings_lines(j);
  ASSERT_EQ(lines.size(), 5u);
  EXPECT_NE(lines[0].find("left-right yes, up-down yes"), std::string::npos) << lines[0];
  EXPECT_NE(lines[1].find("AUTOMATIC (Continuous), between 2000 and 3000 us, now 2500 us"), std::string::npos) << lines[1];
  EXPECT_NE(lines[2].find("20.00 Hz"), std::string::npos) << lines[2];
  EXPECT_NE(lines[3].find("off (the camera runs freely)"), std::string::npos) << lines[3];
  EXPECT_NE(lines[4].find("BayerBG8, 4 x 2"), std::string::npos) << lines[4];
  // Nodes of the older GigE cameras; false as a word; a trigger.
  const auto old = camera_settings_lines({{"ReverseX", "false"}, {"ExposureAuto", "Off"}, {"ExposureTimeAbs", "3000.0"}, {"TriggerMode", "On"}, {"TriggerSource", "Line1"}});
  EXPECT_NE(old[0].find("left-right no, up-down unknown"), std::string::npos) << old[0];
  EXPECT_NE(old[1].find("fixed, now 3000 us"), std::string::npos) << old[1];
  EXPECT_NE(old[2].find("unknown"), std::string::npos);
  EXPECT_NE(old[3].find("ON, source Line1"), std::string::npos) << old[3];
}

class NativeCameraFiles : public ::testing::Test {
 protected:
  void SetUp() override { fs::create_directories(dir_ = fs::temp_directory_path() / ("mscal_native_" + new_id("t"))); }
  void TearDown() override { fs::remove_all(dir_); }
  void put(const std::string& name, const std::string& text) { std::ofstream(dir_ / name) << text; }
  HardwarePolicy policy() { return read_hardware_policy(dir_ / "hardware.json"); }
  fs::path dir_;
};

TEST_F(NativeCameraFiles, OpeningACameraNeedsAFileOfItsOwn) {
  const std::string camera = R"({"schema": "mscal.camera_policy/1", "adapter": "pylon", "serial": "40001234"})";
  put("camera.json", camera);  // alone it opens nothing
  auto none = permitted_camera("pylon", "", policy());
  ASSERT_FALSE(none.ok());
  EXPECT_EQ(none.error().code, "device.gate.hardware");
  EXPECT_FALSE(policy().camera.allowed);
  fs::remove(dir_ / "camera.json");
  // The file as the owner wrote it for the ROS topics does not open a camera.
  put("hardware.json", R"({"schema": "mscal.hardware_policy/1", "hardware_enabled": true})");
  EXPECT_TRUE(policy().hardware_enabled);
  auto ros_only = permitted_camera("pylon", "40001234", policy());
  ASSERT_FALSE(ros_only.ok());
  EXPECT_EQ(ros_only.error().code, "device.gate.camera");
  for (const char* wrong : {"{", "[]", "{}", R"({"schema": "mscal.camera_policy/2", "adapter": "pylon", "serial": "1"})",
                            R"({"schema": "mscal.camera_policy/1", "adapter": "pylon"})", R"({"schema": "mscal.camera_policy/1", "serial": "1"})",
                            R"({"schema": "mscal.camera_policy/1", "adapter": "pylon", "serial": 40001234})"}) {
    put("camera.json", wrong);
    EXPECT_FALSE(policy().camera.allowed) << wrong;
    EXPECT_FALSE(permitted_camera("pylon", "", policy()).ok()) << wrong;
  }
  put("camera.json", camera);
  EXPECT_EQ(permitted_camera("pylon", "", policy()).value(), "40001234");
  EXPECT_EQ(permitted_camera("pylon", "40001234", policy()).value(), "40001234");
  EXPECT_FALSE(permitted_camera("pylon", "40009999", policy()).ok());  // another camera
  EXPECT_FALSE(permitted_camera("other", "", policy()).ok());
}

TEST_F(NativeCameraFiles, ADirectRecordingSaysSoAndKeepsItsReport) {
  Script s;
  s.settings_at_end["ExposureTime"] = "2700";
  for (std::uint64_t i = 1; i <= 30; ++i) {
    if (i == 10) continue;
    s.answers.push_back(picture(i, 1'000'000 + i * 50'000'000));
  }
  auto d = make_native_camera(std::make_unique<FakePort>(s), quick());
  engine::RecordRequest req;
  req.options.out_dir = dir_ / "rec";
  const auto sum = engine::record(*d, req);
  ASSERT_TRUE(sum.ok()) << sum.error().to_string();
  EXPECT_EQ(sum.value().state, "stopped");  // the pictures ended by themselves
  EXPECT_EQ(sum.value().device_report["delivered"], 29);
  const auto m = Json::parse(testing_golden::text_of(dir_ / "rec" / "capture.json"));
  EXPECT_EQ(m["schema"], "mscal.capture/6");
  EXPECT_EQ(m["device"]["adapter"], "pylon");
  EXPECT_EQ(m["settings_snapshot"]["ReverseX"], "1");
  EXPECT_EQ(m["streams"][0]["missing_by_stamps"], 1);
  EXPECT_EQ(m["streams"][0]["lost_transport"], 1);
  EXPECT_EQ(m["device_report"]["picture_numbers"]["missing"], 1);
  EXPECT_EQ(m["device_report"]["settings_changed"]["ExposureTime"], Json::array({"2500", "2700"}));
  const auto check = check_recording(dir_ / "rec");
  ASSERT_TRUE(check.ok());
  EXPECT_TRUE(check.value().ok());
  // Read as a camera's own clock, never as a ROS stamp.
  auto reader = data::open_reader("euroc_asl", dir_ / "rec");
  ASSERT_TRUE(reader.ok()) << reader.error().to_string();
  EXPECT_EQ(reader.value()->time_base()["adapter"], "pylon");
  EXPECT_EQ(reader.value()->stream_times("cam0").clock.reason.find("ROS"), std::string::npos);
  const auto lines = device_report_lines(sum.value().device_report);
  std::string all;
  for (const auto& l : lines) all += l + "\n";
  EXPECT_NE(all.find("delivered 29"), std::string::npos) << all;
  EXPECT_NE(all.find("ExposureTime"), std::string::npos) << all;
}

TEST_F(NativeCameraFiles, AStartedRecordingIsTheNewSchemaFromTheBeginning) {
  Script s;
  auto d = make_native_camera(std::make_unique<FakePort>(s), quick());
  ASSERT_TRUE(d->open().ok());
  RecordOptions o;
  o.out_dir = dir_ / "rec";
  auto rec = Recorder::create(*d, o);
  ASSERT_TRUE(rec.ok());
  const auto m = Json::parse(testing_golden::text_of(dir_ / "rec" / "capture.json"));
  EXPECT_EQ(m["schema"], "mscal.capture/6");
  ASSERT_TRUE(m.contains("device_report"));
  EXPECT_TRUE(m["device_report"].is_null());
}

TEST(NativeCamera, OnlyTheCameraAloneIsCollectedDirectly) {
  for (const auto kind : {engine::CollectKind::CameraImu, engine::CollectKind::LidarImu}) {
    const auto d = engine::direct_camera_source("", kind);
    ASSERT_FALSE(d.ok());
    EXPECT_EQ(d.error().code, "collect.source");
  }
}

}  // namespace
}  // namespace mscal::devices

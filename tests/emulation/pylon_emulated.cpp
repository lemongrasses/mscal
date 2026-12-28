// The pylon adapter with the camera that the SDK itself emulates (BaslerCamEmu). Synthetic: no camera, and no proof about one.
//
// It goes past the gates, which no other program does: therefore it is in no package and not in the suite, asks the SDK
// for the emulated kind only, and refuses to run where there is a network or USB (run.sh gives it a container without).
// What each run must show is written beside each scenario.

#include "../../src/devices/src/pylon_device.cpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iostream>
#include <thread>

#include "mscal/core/fs.hpp"
#include "mscal/engine/recording.hpp"

namespace mscal::devices::pylon {
namespace {

namespace stdfs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr const char* kSerial = "0815-0000";

int g_failed = 0;
template <class T>
void check(bool ok, const std::string& what, const T& seen) {
  std::cout << (ok ? "  ok    " : "  MISS  ") << what << ": " << seen << std::endl;
  g_failed += ok ? 0 : 1;
}

// The emulator (seen with SDK 12.2.1 and 7.4.0) gives no picture numbers and no stamps. Then nothing about them is shown, and mscal must say
// "unknown", never 0.
void not_shown(const std::string& what) { std::cout << "  ----  not shown, the emulator gives none: " << what << std::endl; }

bool sealed() {
  std::error_code ec;
  if (stdfs::exists("/dev/bus/usb", ec)) return false;
  for (const auto& e : stdfs::directory_iterator("/sys/class/net", ec)) {
    if (e.path().filename() != "lo") return false;
  }
  return !ec;
}

struct Plan {
  std::string serial = kSerial;
  std::vector<std::pair<std::string, std::string>> settings;       // of the emulated camera, after opening it
  std::function<void(int nth_call, Pylon::CInstantCamera&)> next;  // before each request for a picture
  std::vector<std::string> not_there;                              // settings the emulator refused
};

void set(Pylon::CInstantCamera& c, const std::string& name, const std::string& value) {
  GenApi::CValuePtr v(c.GetNodeMap().GetNode(name.c_str()));
  if (!v) throw RUNTIME_EXCEPTION("no such setting");
  v->FromString(value.c_str());
}

class EmulatedPort final : public PylonPort {
 public:
  explicit EmulatedPort(Plan& plan) : PylonPort(plan.serial, Pylon::BaslerCamEmuDeviceClass), plan_(plan) {}
  Status open() override {
    MSCAL_TRY(PylonPort::open());
    std::vector<std::pair<std::string, std::string>> all = {
        {"Width", "640"}, {"Height", "480"}, {"PixelFormat", "Mono8"}, {"TriggerMode", "Off"}, {"AcquisitionMode", "Continuous"}, {"AcquisitionFrameRateEnable", "1"}, {"AcquisitionFrameRateAbs", "20"}};
    all.insert(all.end(), plan_.settings.begin(), plan_.settings.end());
    for (const auto& [name, value] : all) {
      try {
        set(*camera_, name, value);
      } catch (const GenICam::GenericException& e) {
        plan_.not_there.push_back(name + "=" + value + " (" + e.GetDescription() + ")");
      }
    }
    return ok_status();
  }
  Result<Next> next(int timeout_ms, PortPicture& out, std::string& why) override {
    if (plan_.next) plan_.next(calls_++, *camera_);
    auto got = PylonPort::next(timeout_ms, out, why);
    if (got.ok() && got.value() == Next::Picture && raw_.size() < 3) {
      raw_.push_back("block ID " + std::to_string(result_->GetBlockID()) + ", time stamp " + std::to_string(result_->GetTimeStamp()) + ", image number " +
                     std::to_string(result_->GetImageNumber()));
      if (raw_.size() == 3) std::cout << "  the SDK gives: " << raw_[0] << "; " << raw_[1] << "; " << raw_[2] << std::endl;
    }
    return got;
  }

 private:
  Plan& plan_;
  int calls_ = 0;
  std::vector<std::string> raw_;
};

struct Seen final : engine::RecordObserver {
  std::vector<std::int64_t> stamps;
  std::size_t without_stamp = 0, lost_told = 0;
  std::vector<std::string> lines, encodings;
  DeviceIdentity id;
  std::vector<std::uint8_t> first;
  Json settings;
  Status opened(const Device& d) override {
    id = d.identity(), settings = d.settings_snapshot();
    lines = camera_settings_lines(settings);
    return ok_status();
  }
  void image(const ImageSample& s) override {
    if (s.stamp.device_ns) stamps.push_back(*s.stamp.device_ns);
    else ++without_stamp;
    if (first.empty()) first = s.data;
    if (encodings.empty() || encodings.back() != s.encoding) encodings.push_back(s.encoding);
  }
  void lost(const std::string&, std::size_t total) override { lost_told = total; }
};

struct Outcome {
  Seen seen;
  Json manifest, report;
  std::string state, reason, error;
  double took_s = 0;
};

Outcome run(const std::string& name, Plan& plan, double duration_s, const stdfs::path& base) {
  std::cout << "\n== " << name << std::endl;
  Outcome o;
  auto device = make_native_camera(std::make_unique<EmulatedPort>(plan));
  engine::RecordRequest req;
  req.options.out_dir = base / std::to_string(Clock::now().time_since_epoch().count());
  req.max_duration_s = duration_s;
  const auto t0 = Clock::now();
  auto sum = engine::record(*device, req, nullptr, &o.seen);
  o.took_s = std::chrono::duration<double>(Clock::now() - t0).count();
  for (const auto& n : plan.not_there) std::cout << "  the emulator refused " << n << "\n";
  if (!sum.ok()) {
    o.error = sum.error().to_string();
    std::cout << "  error: " << o.error << "\n";
    return o;
  }
  o.state = sum.value().state, o.reason = sum.value().stop_reason, o.report = sum.value().device_report;
  if (auto text = read_file(req.options.out_dir / "capture.json"); text.ok()) o.manifest = Json::parse(text.value());
  std::cout << "  " << o.state << (o.reason.empty() ? "" : ": " + o.reason) << " (" << o.took_s << " s)\n";
  for (const auto& l : device_report_lines(o.report)) std::cout << "  | " << l << "\n";
  return o;
}

Json stream(const Outcome& o) { return o.manifest.value("streams", Json::array()).empty() ? Json::object() : o.manifest["streams"][0]; }

std::pair<double, bool> steps(const std::vector<std::int64_t>& t) {  // median step in ms, all of them forward
  std::vector<double> d;
  for (std::size_t i = 1; i < t.size(); ++i) d.push_back(static_cast<double>(t[i] - t[i - 1]) * 1e-6);
  if (d.empty()) return {0, false};
  const bool forward = std::all_of(d.begin(), d.end(), [](double x) { return x > 0; });
  std::nth_element(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
  return {d[d.size() / 2], forward};
}

int all(const stdfs::path& base) {
  const auto delivered = [](const Outcome& o) { return o.report.value("delivered", -1); };
  const auto missing = [](const Outcome& o) { return o.report.is_object() ? o.report["picture_numbers"]["missing"] : Json(); };
  const auto by_stamps = [](const Outcome& o) { return stream(o).value("missing_by_stamps", Json()); };
  {
    Plan p;
    p.serial = "0815-9999";
    const auto o = run("a serial that is not there", p, 1, base);
    check(o.error.find("device.not_found") != std::string::npos, "refused as not found", o.error);
  }
  {
    Plan p;
    p.settings = {{"AcquisitionMode", "SingleFrame"}};  // the emulator's own default, and found with it
    const auto o = run("a camera set to send one picture", p, 1, base);
    check(o.error.find("AcquisitionMode SingleFrame") != std::string::npos, "refused, with the reason", o.error);
  }
  {
    Plan p;
    const auto o = run("plain, 5 s", p, 5, base);
    std::cout << "  camera " << o.seen.id.model << ", serial " << o.seen.id.serial << ", " << o.seen.id.transport << ", firmware " << o.seen.id.firmware << "\n";
    for (const auto& l : o.seen.lines) std::cout << "  | " << l << "\n";
    std::cout << "  settings read: " << o.seen.settings.dump() << "\n  SDK: " << o.report.value("sdk_statistics", Json()).dump() << "\n  first number "
              << o.report["picture_numbers"].value("first", Json()).dump() << ", first ticks " << o.report["stamp"].value("first_ticks", Json()).dump() << "\n";
    check(o.state == "complete" && o.manifest["schema"] == "mscal.capture/6", "complete, capture/6", o.state);
    check(std::abs(delivered(o) - 100) <= 5, "about 100 pictures", delivered(o));
    if (o.report["picture_numbers"]["first"].is_null()) {
      not_shown("picture numbers");
      check(missing(o).is_null() && stream(o)["lost_transport"].is_null(), "missing numbers: unknown", missing(o).dump());
    } else {
      check(missing(o) == Json(0), "numbers given, none missing", missing(o).dump());
    }
    check(o.report.value("failed", -1) == 0 && o.report.value("skipped_by_sdk", -1) == 0, "none failed or skipped", o.report.value("failed", -1));
    const auto [step, forward] = steps(o.seen.stamps);
    if (o.report["stamp"]["first_ticks"].is_null()) {
      not_shown("stamps");
      check(o.seen.stamps.empty() && by_stamps(o).is_null(), "missing by the stamps: unknown", by_stamps(o).dump());
    } else {
      check(o.seen.without_stamp == 0 && forward && std::abs(step - 50) <= 2, "stamps forward, 50 ms apart", step);
    }
    check(o.report.value("settings_changed", Json()) == Json::object(), "no setting changed", o.report.value("settings_changed", Json()).dump());
    check(o.report.value("sdk_statistics", Json::object()).size() > 1, "the SDK's own counts", o.report.value("sdk_statistics", Json()).size());
  }
  {
    Plan p;
    p.next = [](int n, Pylon::CInstantCamera& c) {
      if (n != 20) return;
      set(c, "ForceFailedBufferCount", "3");
      GenApi::CCommandPtr(c.GetNodeMap().GetNode("ForceFailedBuffer"))->Execute();
    };
    const auto o = run("three pictures fail", p, 4, base);
    check(o.report.value("failed", -1) == 3, "3 failed", o.report.value("failed", -1));
    check(!o.report.value("errors", Json::array()).empty(), "in the SDK's words", o.report.value("errors", Json()).dump());
    check(delivered(o) >= 70, "it goes on afterwards", delivered(o));
    if (missing(o).is_null()) not_shown("whether a failed picture has a number");
    else check(missing(o) == Json(0), "a failed picture has a number", missing(o).dump());
    if (by_stamps(o).is_null()) not_shown("3 missing by the stamps");
    else check(by_stamps(o) == Json(3), "3 missing by the stamps", by_stamps(o).dump());
  }
  {
    Plan p;
    p.settings = {{"PixelFormat", "BayerBG8"}};
    const auto o = run("Bayer", p, 1.5, base);
    check(stream(o).value("pixel_format", "") == "bayer_bggr8" && delivered(o) > 20, "recorded as the sensor's pattern", stream(o).value("pixel_format", ""));
    check(o.seen.first.size() == 640 * 480, "one byte per pixel", o.seen.first.size());
  }
  for (const char* format : {"Mono16", "RGB8Packed", "BGR8Packed"}) {
    Plan p;
    p.settings = {{"PixelFormat", format}};
    const auto o = run(format, p, 1.5, base);
    const bool mono = std::string(format) == "Mono16";
    check(p.not_there.empty() && o.state == "complete" && delivered(o) > 20 && o.seen.first.size() == (mono ? 2u : 3u) * 640 * 480,
          "recorded as " + stream(o).value("pixel_format", std::string()), o.seen.first.size());
  }
  {
    Plan p;
    p.settings = {{"TriggerSource", "Software"}, {"TriggerMode", "On"}};
    const auto o = run("it waits for a trigger that nobody gives", p, 20, base);
    check(o.state == "stopped" && o.reason.find("trigger") != std::string::npos && o.reason.find("Software") != std::string::npos, "says so", o.reason);
    check(o.took_s < 8 && delivered(o) == 0, "after 5 s, without a picture", o.took_s);
  }
  {
    Plan p;
    p.next = [](int n, Pylon::CInstantCamera& c) {
      if (n == 20) set(c, "ExposureTimeAbs", "4321");
    };
    const auto o = run("the exposure changes during the recording", p, 2, base);
    const Json c = o.report.value("settings_changed", Json::object());
    check(c.contains("ExposureTimeAbs") && c["ExposureTimeAbs"][1].dump().find("4321") != std::string::npos, "named, with both values", c.dump());
  }
  for (const double pause : {1.0, 4.0}) {
    Plan p;
    p.next = [pause](int n, Pylon::CInstantCamera&) {
      if (n == 20) std::this_thread::sleep_for(std::chrono::duration<double>(pause));
    };
    const auto o = run("the computer stands still for " + std::to_string(pause) + " s", p, pause + 3, base);
    std::cout << "  SDK: " << o.report.value("sdk_statistics", Json()).dump() << "\n";
    const int expected = o.report.value("expected_by_rate", 0), fewer = expected - delivered(o);
    if (pause < 1.5) check(std::abs(fewer) <= 2, "nothing lost (30 buffers): as many as the frame rate says", fewer);
    else check(fewer > 30 && fewer < 70, "about 50 fewer than the frame rate says", fewer);
    if (missing(o).is_null() || by_stamps(o).is_null()) {
      not_shown("the loss by picture numbers and by stamps");
      continue;
    }
    const int gone = missing(o).is_number() ? missing(o).get<int>() : -1, stamps = by_stamps(o).is_number() ? by_stamps(o).get<int>() : -1;
    if (pause < 1.5) check(gone == 0 && stamps == 0, "nothing lost (30 buffers)", std::to_string(gone) + " by numbers, " + std::to_string(stamps) + " by stamps");
    else check(gone > 30 && gone < 70 && std::abs(gone - stamps) <= 2, "about 50 lost, and told both ways", std::to_string(gone) + " by numbers, " + std::to_string(stamps) + " by stamps");
    check(static_cast<int>(o.seen.lost_told) == std::max(gone, 0), "told while recording", o.seen.lost_told);
  }
  {
    Plan p;
    p.next = [](int n, Pylon::CInstantCamera& c) {
      if (n == 20) c.StopGrabbing();
    };
    const auto o = run("the grabbing ends under us", p, 10, base);
    check(o.state == "stopped" && o.reason.find("the camera is gone") != std::string::npos && o.took_s < 3, "says so at once", o.reason);
  }
  {
    Plan p;
    p.next = [](int n, Pylon::CInstantCamera& c) {
      if (n == 20) c.DestroyDevice();
    };
    const auto o = run("the camera object is destroyed under us", p, 10, base);
    check(o.state == "stopped" && o.reason.find("camera") != std::string::npos && o.took_s < 6, "ends and says so", o.reason);
  }
  {
    Plan p;
    const auto o = run("and it opens again", p, 1, base);
    check(o.state == "complete" && delivered(o) > 10, "pictures", delivered(o));
  }
  return g_failed;
}

}  // namespace
}  // namespace mscal::devices::pylon

int main() {
  using namespace mscal::devices::pylon;
  if (!sealed()) {
    std::cerr << "pylon_emulated runs only without a network and without USB: use tests/emulation/run.sh\n";
    return 2;
  }
  setenv("PYLON_CAMEMU", "1", 1);
  const auto base = stdfs::temp_directory_path() / "pylon_emulated";
  std::cout << "SDK " << Pylon::GetPylonVersionString() << ", emulated camera only\n";
  const int failed = all(base);
  std::cout << "\n" << (failed == 0 ? std::string("all as expected") : std::to_string(failed) + " not as expected") << std::endl;
  return failed == 0 ? 0 : 1;
}

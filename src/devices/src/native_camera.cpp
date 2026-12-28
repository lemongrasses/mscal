#include "mscal/devices/native_camera.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>

#include "mscal/core/parse.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::devices {
namespace {

using Clock = std::chrono::steady_clock;

std::int64_t steady_ns(Clock::time_point t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }
double seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }

// Read once at the start and once at the end. ReverseX/Y, the region's offsets and binning / decimation change which colour a
// pixel of a Bayer frame carries. TriggerMode is that of the selected trigger only: selecting another would be a write.
constexpr const char* kSettings[] = {
    "DeviceModelName", "DeviceSerialNumber", "DeviceFirmwareVersion", "PixelFormat", "Width", "Height", "OffsetX", "OffsetY", "ReverseX", "ReverseY",
    "BinningHorizontal", "BinningVertical", "BinningHorizontalMode", "BinningVerticalMode", "DecimationHorizontal", "DecimationVertical",
    "ExposureMode", "ExposureAuto", "ExposureTime", "ExposureTimeAbs", "AutoExposureTimeLowerLimit", "AutoExposureTimeUpperLimit",
    "AutoExposureTimeAbsLowerLimit", "AutoExposureTimeAbsUpperLimit", "GainAuto", "Gain", "GainRaw", "Gamma", "AcquisitionMode", "TriggerSelector",
    "TriggerMode", "TriggerSource", "TriggerActivation", "AcquisitionFrameRateEnable", "AcquisitionFrameRate", "AcquisitionFrameRateAbs",
    "ResultingFrameRate", "ResultingFrameRateAbs", "BslResultingAcquisitionFrameRate", "SensorShutterMode", "ShutterMode", "ChunkModeActive",
    "GevTimestampTickFrequency", "PtpEnable", "PtpStatus", "GevIEEE1588", "GevIEEE1588Status", "UserSetSelector", "UserSetDefault",
    "UserSetDefaultSelector", "GevSCPSPacketSize", "GevSCPD", "GevSCFTD", "DeviceLinkThroughputLimitMode", "DeviceLinkThroughputLimit"};

std::string text(const Json& j, std::initializer_list<const char*> names) {
  for (const char* n : names) {
    if (j.is_object() && j.contains(n) && j[n].is_string() && !j[n].get_ref<const std::string&>().empty()) return j[n];
  }
  return {};
}

std::string number(const std::string& s, const char* format) {
  const auto v = parse_double(s);
  if (!v) return s;
  char b[64];
  std::snprintf(b, sizeof(b), format, *v);
  return b;
}

std::string on_off(std::string s) {
  for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s.empty() ? "unknown" : s == "1" || s == "true" || s == "on" ? "yes" : "no";
}

// Mono or Bayer pixels without the row padding, 10 / 12-bit packed values unpacked. False when the buffer does not hold them.
bool copy_raw(const PortPicture& p, const data::SensorFormat& f, ImageSample& s) {
  if (!p.data || p.width <= 0 || p.height <= 0) return false;
  const auto w = static_cast<std::size_t>(p.width), h = static_cast<std::size_t>(p.height);
  if (f.packing == data::SensorFormat::Packing::None) {
    const std::size_t row = w * static_cast<std::size_t>(f.recorded.bytes_per_value());
    if (p.bytes < h * (row + p.row_padding) - p.row_padding) return false;
    s.data.resize(row * h);
    for (std::size_t y = 0; y < h; ++y) std::memcpy(s.data.data() + y * row, p.data + y * (row + p.row_padding), row);
    return true;
  }
  if (p.row_padding != 0) return false;  // packed rows with padding: layout not confirmed, so refused
  auto v = data::unpack_values(p.data, p.bytes, w * h, f);
  if (!v.ok()) return false;
  s.data.resize(w * h * 2);
  std::memcpy(s.data.data(), v.value().data(), s.data.size());
  return true;
}

class NativeCamera final : public Device {
 public:
  NativeCamera(std::unique_ptr<CameraPort> port, NativeCameraOptions o) : port_(std::move(port)), opt_(o) {}
  ~NativeCamera() override { stop(); }

  DeviceIdentity identity() const override { return port_->identity(); }
  std::vector<StreamDesc> streams() const override {
    return {{"cam0", "images", rate_hz_, "device:basler " + port_->identity().serial + " timestamp counter (unit and epoch unconfirmed)",
             recorded_format_, source_format_}};
  }

  Status open() override {
    MSCAL_TRY(port_->open());
    before_ = read_settings();
    if (const std::string mode = text(before_, {"AcquisitionMode"}); !mode.empty() && mode != "Continuous") {
      return make_error("device.settings", "the camera is set to stop by itself after its first pictures (AcquisitionMode " + mode +
                                               "), so nothing can be recorded. mscal does not change the camera's settings: start the camera's own "
                                               "driver once, or set the mode to Continuous with Basler's viewer");
    }
    for (const char* n : {"ResultingFrameRate", "ResultingFrameRateAbs", "BslResultingAcquisitionFrameRate"}) {
      if (const auto v = parse_double(text(before_, {n})); v && *v > 0) {
        rate_hz_ = *v;
        break;
      }
    }
    if (const auto f = parse_int64(text(before_, {"GevTimestampTickFrequency"})); f && *f > 0) {
      ticks_per_s_ = static_cast<std::uint64_t>(*f), ticks_read_ = true;
    }
    source_format_ = text(before_, {"PixelFormat"});
    const auto f = data::sensor_format(source_format_);
    recorded_format_ = f ? f->recorded.name : "bgr8";
    const std::string transport = port_->identity().transport;
    numbers_ = PictureNumbers(transport.find("GigE") != std::string::npos || transport.find("GEV") != std::string::npos);
    open_ = true;
    return ok_status();
  }

  Status start(StreamSink& sink) override {
    if (!open_) return make_error("device.state", "open() first");
    if (thread_.joinable()) return make_error("device.state", "it runs already");
    stopping_ = false;
    {
      std::lock_guard<std::mutex> lock(mu_);
      ended_.clear();
      finished_ = false;
    }
    MSCAL_TRY(port_->start());
    began_ = Clock::now();
    running_ = true;
    thread_ = std::thread([this, &sink] { grab(sink); });
    return ok_status();
  }

  void stop() override {
    stopping_ = true;
    if (thread_.joinable()) thread_.join();
    if (!running_) return;
    running_ = false;
    stopped_ = Clock::now();
    if (!gone_) {  // while it still grabs: afterwards the SDK's counts may not be readable
      statistics_ = port_->statistics();
      after_ = read_settings();
    }
    port_->stop();
    ended_report_ = true;
  }

  bool wait_finished(double timeout_s) override {
    std::unique_lock<std::mutex> lock(mu_);
    return cv_.wait_for(lock, std::chrono::duration<double>(timeout_s), [&] { return finished_; });
  }
  std::string ended_by_itself() const override {
    std::lock_guard<std::mutex> lock(mu_);
    return ended_;
  }

  Json settings_snapshot() const override {
    if (!open_) return {{"read_only", true}, {"note", "camera not opened"}};
    Json s = before_;
    s["read_only"] = true;
    return s;
  }

  // After stop(); null values before it.
  std::optional<Json> end_report() const override {
    if (!ended_report_) return Json();
    std::lock_guard<std::mutex> lock(mu_);
    Json errors = Json::array();
    for (const auto& [why, n] : errors_) errors.push_back({{"count", n}, {"what", why}});
    const double lasted = seconds(stopped_ - began_);
    Json r = {{"stream", "cam0"},
              {"grabbing_s", lasted},
              {"delivered", delivered_},
              {"expected_by_rate", rate_hz_ > 0 ? Json(std::llround(lasted * rate_hz_)) : Json()},
              {"last_picture_before_stop_s", delivered_ > 0 ? Json(seconds(stopped_ - last_)) : Json()},
              {"failed", failed_},
              {"not_copied", not_copied_},
              {"skipped_by_sdk", skipped_},
              {"errors", errors},
              {"picture_numbers",
               {{"missing", numbers_.any() ? Json(numbers_.missing()) : Json()},
                {"breaks", numbers_.breaks()},
                {"first", numbers_.first() ? Json(*numbers_.first()) : Json()}}},
              {"stamp",
               {{"ticks_per_s", ticks_per_s_},
                {"ticks_per_s_from", ticks_read_ ? "camera" : "assumed (the camera does not say)"},
                {"first_ticks", first_ticks_ ? Json(*first_ticks_) : Json()},
                {"confirmed", false}}},
              {"sdk_statistics", statistics_},
              {"settings_changed", after_.is_null() ? Json() : changed_settings(before_, after_)}};
    return r;
  }

 private:
  Json read_settings() {
    Json s = Json::object();
    for (const char* name : kSettings) {
      if (const std::string v = port_->read(name); !v.empty()) s[name] = v;
    }
    return s;
  }

  void end(const std::string& why) {
    {
      std::lock_guard<std::mutex> lock(mu_);
      ended_ = why;
      finished_ = true;
    }
    cv_.notify_all();
  }
  void note_error(const std::string& why) {  // under mu_
    const std::string what = why.empty() ? "no reason given" : why;
    if (errors_.size() < 20 || errors_.count(what)) ++errors_[what];
    else ++errors_["others"];
  }

  std::string nothing_came() const {
    std::string s = "the camera sent no picture for " + number(std::to_string(opt_.no_picture_s), "%g") + " s";
    if (text(before_, {"TriggerMode"}) == "On") {
      s += ": it waits for a trigger (" + text(before_, {"TriggerSelector"}) + ", source " + text(before_, {"TriggerSource"}) +
           "). mscal does not change the camera's settings";
    }
    return s;
  }

  void grab(StreamSink& sink) {
    Clock::time_point newest = began_;
    bool any = false;
    std::optional<std::size_t> told;  // a camera without numbers: the loss is not known, so nothing is said
    int in_a_row = 0;
    while (!stopping_) {
      PortPicture p;
      std::string why;
      auto got = port_->next(opt_.timeout_ms, p, why);
      const auto now = Clock::now();
      if (!got.ok()) {
        {
          std::lock_guard<std::mutex> lock(mu_);
          note_error(got.error().message);
        }
        if (++in_a_row >= opt_.errors_in_a_row) return end("the camera cannot be read any more: " + got.error().message);
        std::this_thread::sleep_for(std::chrono::duration<double>(opt_.error_pause_s));
        continue;
      }
      in_a_row = 0;
      if (got.value() == CameraPort::Next::Gone) {
        gone_ = true;
        return end("the camera is gone" + (why.empty() ? "" : ": " + why));
      }
      if (got.value() == CameraPort::Next::Picture) {
        ImageSample s;
        const bool taken = take(p, now, s);
        std::optional<std::size_t> missing;
        {
          std::lock_guard<std::mutex> lock(mu_);
          if (numbers_.any()) missing = numbers_.missing();
          if (taken) ++delivered_, last_ = now;
        }
        if (missing != told) {
          if (!told) sink.lost("cam0", 0);
          if (told = missing; *missing > 0) sink.lost("cam0", *missing);
        }
        if (taken) {
          newest = now, any = true;
          sink.image(std::move(s));
          continue;
        }
      }
      const double silent = seconds(now - newest);
      if (!any && silent >= opt_.no_picture_s) {
        std::string s = nothing_came();
        std::lock_guard<std::mutex> lock(mu_);
        if (failed_ + not_copied_ > 0) s = "every picture of the camera failed: " + errors_.begin()->first;
        ended_ = s, finished_ = true;
        cv_.notify_all();
        return;
      }
      if (any && silent >= opt_.silence_s) return end("no usable picture came from the camera any more for " + number(std::to_string(opt_.silence_s), "%g") + " s");
    }
  }

  bool take(const PortPicture& p, Clock::time_point now, ImageSample& s) {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (p.number) numbers_.add(*p.number);
      skipped_ += p.skipped;
      if (!p.ok) {
        ++failed_;
        note_error(p.error);
        return false;
      }
      if (!first_ticks_ && p.ticks > 0) first_ticks_ = p.ticks;
    }
    s.stream = "cam0";
    s.stamp.host_ns = steady_ns(now);
    s.stamp.device_ns = ticks_to_ns(p.ticks, ticks_per_s_);
    s.width = p.width, s.height = p.height;
    // The frame's own pixel type, not the setting read at open(): mono and Bayer frames are passed on as the sensor gave them.
    bool copied = false;
    if (const auto f = data::sensor_format(p.format)) {
      s.encoding = f->recorded.name;
      copied = copy_raw(p, *f, s);
    } else {
      s.encoding = "bgr8";
      copied = port_->to_bgr(s.data) && s.data.size() == static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height) * 3;
    }
    if (copied) return true;
    std::lock_guard<std::mutex> lock(mu_);
    ++not_copied_;
    note_error("a picture of format " + p.format + " could not be copied");
    return false;
  }

  std::unique_ptr<CameraPort> port_;
  const NativeCameraOptions opt_;
  // Written by open() and stop(), when no thread runs.
  Json before_, after_, statistics_;
  double rate_hz_ = 0;
  std::uint64_t ticks_per_s_ = 1'000'000'000;  // Basler's table: every model but some GigE ones, and those say theirs
  bool ticks_read_ = false, open_ = false, running_ = false, ended_report_ = false;
  std::string source_format_, recorded_format_ = "bgr8";
  Clock::time_point began_, stopped_;
  std::thread thread_;
  std::atomic<bool> stopping_{false}, gone_{false};
  mutable std::mutex mu_;  // the rest
  std::condition_variable cv_;
  bool finished_ = false;
  std::string ended_;
  PictureNumbers numbers_;
  std::size_t delivered_ = 0, failed_ = 0, not_copied_ = 0, skipped_ = 0;
  std::map<std::string, std::size_t> errors_;
  std::optional<std::uint64_t> first_ticks_;
  Clock::time_point last_;
};

}  // namespace

std::unique_ptr<Device> make_native_camera(std::unique_ptr<CameraPort> port, NativeCameraOptions options) {
  return std::make_unique<NativeCamera>(std::move(port), options);
}

std::optional<std::int64_t> ticks_to_ns(std::uint64_t ticks, std::uint64_t f) {
  if (ticks == 0 || f == 0) return std::nullopt;
  constexpr std::uint64_t k = 1'000'000'000;
  const std::uint64_t s = ticks / f, rest = ticks % f;
  if (s > static_cast<std::uint64_t>(INT64_MAX) / k - 1 || rest > UINT64_MAX / k) return std::nullopt;
  return static_cast<std::int64_t>(s * k + rest * k / f);
}

void PictureNumbers::add(std::uint64_t n) {
  if (!first_) first_ = n;
  if (last_) {
    if (n > *last_) {
      missing_ += static_cast<std::size_t>(n - *last_ - 1);
    } else if (wraps_ && *last_ <= 65535 && n >= 1 && (65535 - *last_) + n < 32768) {
      missing_ += static_cast<std::size_t>((65535 - *last_) + n - 1);
    } else {
      ++breaks_;
    }
  }
  last_ = n;
}

std::vector<std::string> camera_settings_lines(const Json& s) {
  const auto unknown = [](const std::string& v) { return v.empty() ? std::string("unknown") : v; };
  const std::string low = text(s, {"AutoExposureTimeLowerLimit", "AutoExposureTimeAbsLowerLimit"}),
                    high = text(s, {"AutoExposureTimeUpperLimit", "AutoExposureTimeAbsUpperLimit"}),
                    now = text(s, {"ExposureTime", "ExposureTimeAbs"}), automatic = text(s, {"ExposureAuto"});
  std::string exposure = automatic.empty() ? "unknown whether automatic" : automatic == "Off" ? "fixed" : "AUTOMATIC (" + automatic + ")";
  if (automatic != "Off" && !low.empty() && !high.empty()) exposure += ", between " + number(low, "%.0f") + " and " + number(high, "%.0f") + " us";
  exposure += now.empty() ? ", time unknown" : ", now " + number(now, "%.0f") + " us";
  const std::string mode = text(s, {"TriggerMode"});
  std::string trigger = mode.empty() ? "unknown" : mode == "Off" ? "off (the camera runs freely)" : "ON, source " + unknown(text(s, {"TriggerSource"})) + ": it waits for a signal";
  if (!mode.empty() && !text(s, {"TriggerSelector"}).empty()) trigger += " [" + text(s, {"TriggerSelector"}) + "]";
  const std::string rate = text(s, {"ResultingFrameRate", "ResultingFrameRateAbs", "BslResultingAcquisitionFrameRate"});
  return {"flip:       left-right " + on_off(text(s, {"ReverseX"})) + ", up-down " + on_off(text(s, {"ReverseY"})),
          "exposure:   " + exposure,
          "frame rate: " + (rate.empty() ? std::string("unknown") : number(rate, "%.2f") + " Hz"),
          "trigger:    " + trigger,
          "format:     " + unknown(text(s, {"PixelFormat"})) + ", " + unknown(text(s, {"Width"})) + " x " + unknown(text(s, {"Height"}))};
}

Json changed_settings(const Json& a, const Json& b) {
  Json out = Json::object();
  const auto of = [](const Json& j, const std::string& k) { return j.is_object() && j.contains(k) ? j[k] : Json(); };
  for (const Json* j : {&a, &b}) {
    if (!j->is_object()) continue;
    for (const auto& [k, v] : j->items()) {
      if (of(a, k) != of(b, k)) out[k] = Json::array({of(a, k), of(b, k)});
    }
  }
  return out;
}

std::vector<std::string> device_report_lines(const Json& r) {
  if (!r.is_object()) return {};
  const auto n = [&](const Json& v) { return v.is_null() ? std::string("unknown") : v.dump(); };
  const Json numbers = r.value("picture_numbers", Json::object()), stamp = r.value("stamp", Json::object());
  std::vector<std::string> out;
  out.push_back("pictures delivered " + n(r.value("delivered", Json())) + ", expected by the frame rate " + n(r.value("expected_by_rate", Json())) + " in " +
                number(n(r.value("grabbing_s", Json())), "%.1f") + " s; the last one " +
                number(n(r.value("last_picture_before_stop_s", Json())), "%.2f") + " s before the end");
  out.push_back("missing by the camera's own numbers: " + n(numbers.value("missing", Json())) +
                (numbers.value("breaks", 0) > 0 ? " (the numbers started again " + n(numbers["breaks"]) + " times)" : ""));
  out.push_back("failed " + n(r.value("failed", Json())) + ", not copied " + n(r.value("not_copied", Json())) + ", skipped by the SDK " +
                n(r.value("skipped_by_sdk", Json())));
  for (const auto& e : r.value("errors", Json::array())) out.push_back("  " + n(e.value("count", Json())) + " x " + e.value("what", std::string()));
  out.push_back("camera clock: " + n(stamp.value("ticks_per_s", Json())) + " ticks per second, " + stamp.value("ticks_per_s_from", std::string()));
  std::string changed;
  const Json c = r.value("settings_changed", Json());
  if (c.is_object()) {
    for (const auto& [k, v] : c.items()) changed += (changed.empty() ? "" : ", ") + k + " " + n(v[0]) + " -> " + n(v[1]);
  }
  out.push_back("settings at the end: " + (c.is_null() ? std::string("could not be read") : changed.empty() ? "as at the start" : "changed: " + changed));
  return out;
}

}  // namespace mscal::devices

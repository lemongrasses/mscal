#include "mscal/devices/recorder.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <mutex>
#include <thread>
#include <variant>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/time.hpp"
#include "mscal/core/version.hpp"

namespace mscal::devices {
namespace {

using Sample = std::variant<ImageSample, ImuSample, CloudSample>;

std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::int64_t utc_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

bool known_clock(const std::string& c) { return !c.empty() && c != "unknown"; }

struct StreamState {
  StreamDesc desc;
  StreamCounts counts;
  std::int64_t last = 0;
  bool any = false;
  std::ofstream csv, stamps;
};

}  // namespace

std::size_t RecordSummary::dropped() const {
  std::size_t n = 0;
  for (const auto& [name, c] : streams) n += c.dropped_queue + c.dropped_time;
  return n;
}

struct Recorder::Impl {
  RecordOptions opt;
  DeviceIdentity identity;
  Json settings;
  std::int64_t anchor_steady = 0, anchor_utc = 0;
  std::string started_utc;
  fs::path mav0;
  std::map<std::string, StreamState> streams;
  std::mutex mu;
  std::condition_variable cv, space;
  std::deque<Sample> queue;
  bool closing = false, finished = false;
  std::string error;  // first write error
  std::thread writer;

  bool admit(const std::string& stream, const char* kind) {
    std::unique_lock<std::mutex> lock(mu);
    auto it = streams.find(stream);
    if (it == streams.end() || it->second.desc.kind != kind || closing) return false;
    ++it->second.counts.received;
    if (opt.wait_when_full) space.wait(lock, [&] { return queue.size() < opt.queue_capacity || closing; });
    if (queue.size() >= opt.queue_capacity || closing) {
      ++it->second.counts.dropped_queue;
      return false;
    }
    return true;
  }
  void push(Sample s) {
    {
      std::lock_guard<std::mutex> lock(mu);
      queue.push_back(std::move(s));
    }
    cv.notify_one();
  }

  // The data.csv time of a sample, or nullopt when it has none in this time base.
  std::optional<std::int64_t> written_time(const Stamp& st) const {
    if (opt.time_base == TimeBase::Device) return st.device_ns;
    return st.host_ns - anchor_steady + anchor_utc;
  }

  void fail(const std::string& what) {
    std::lock_guard<std::mutex> lock(mu);
    if (error.empty()) error = what;
  }

  // Common bookkeeping; returns the written time when the sample is to be written.
  std::optional<std::int64_t> accept(StreamState& s, const Stamp& st) {
    const auto t = written_time(st);
    std::lock_guard<std::mutex> lock(mu);
    if (!t || (s.any && *t <= s.last)) {
      ++s.counts.dropped_time;
      return std::nullopt;
    }
    s.last = *t, s.any = true;
    ++s.counts.written;
    return t;
  }
  void stamp_line(StreamState& s, std::int64_t t, const Stamp& st) {
    s.stamps << t << ',' << (st.device_ns ? std::to_string(*st.device_ns) : std::string()) << ',' << st.host_ns << '\n';
  }

  void write(ImageSample& x) {
    auto& s = streams.at(x.stream);
    const auto t = accept(s, x.stamp);
    if (!t) return;
    std::string ext = ".png";
    const fs::path dir = mav0 / x.stream / "data";
    if (x.encoding == "png" || x.encoding == "jpeg") {
      if (x.encoding == "jpeg") ext = ".jpg";
      std::ofstream f(dir / (std::to_string(*t) + ext), std::ios::binary);
      f.write(reinterpret_cast<const char*>(x.data.data()), static_cast<std::streamsize>(x.data.size()));
      if (!f) return fail("cannot write " + (dir / (std::to_string(*t) + ext)).string());
    } else {
      int type = -1;
      if (x.encoding == "mono8") type = CV_8UC1;
      else if (x.encoding == "mono16") type = CV_16UC1;
      else if (x.encoding == "bgr8" || x.encoding == "rgb8") type = CV_8UC3;
      const std::size_t bytes = static_cast<std::size_t>(x.width) * static_cast<std::size_t>(x.height) *
                                (type == CV_16UC1 ? 2u : type == CV_8UC3 ? 3u : 1u);
      if (type < 0 || x.width <= 0 || x.height <= 0 || x.data.size() != bytes) {
        return fail("image of stream " + x.stream + ": unsupported encoding '" + x.encoding + "' or wrong size");
      }
      cv::Mat img(x.height, x.width, type, x.data.data());
      cv::Mat out = img;
      if (x.encoding == "rgb8") cv::cvtColor(img, out, cv::COLOR_RGB2BGR);
      if (!cv::imwrite((dir / (std::to_string(*t) + ext)).string(), out)) return fail("cannot write an image of " + x.stream);
    }
    s.csv << *t << ',' << *t << ext << '\n';
    stamp_line(s, *t, x.stamp);
  }
  void write(ImuSample& x) {
    auto& s = streams.at(x.stream);
    const auto t = accept(s, x.stamp);
    if (!t) return;
    char b[256];
    std::snprintf(b, sizeof(b), "%lld,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", static_cast<long long>(*t), x.gyro[0], x.gyro[1],
                  x.gyro[2], x.accel[0], x.accel[1], x.accel[2]);
    s.csv << b;
    stamp_line(s, *t, x.stamp);
  }
  void write(CloudSample& x) {
    auto& s = streams.at(x.stream);
    const auto t = accept(s, x.stamp);
    if (!t) return;
    const bool timed = !x.time_s.empty() && x.time_s.size() == x.points.size();
    const std::string name = std::to_string(*t) + (timed ? ".xyzit" : ".bin");
    std::ofstream f(mav0 / x.stream / "data" / name, std::ios::binary);
    for (std::size_t i = 0; i < x.points.size(); ++i) {
      f.write(reinterpret_cast<const char*>(x.points[i].data()), sizeof(float) * 4);
      if (timed) f.write(reinterpret_cast<const char*>(&x.time_s[i]), sizeof(float));
    }
    if (!f) return fail("cannot write " + name);
    s.csv << *t << ',' << name << '\n';
    stamp_line(s, *t, x.stamp);
  }

  void run() {
    for (;;) {
      Sample s;
      {
        std::unique_lock<std::mutex> lock(mu);
        cv.wait(lock, [&] { return !queue.empty() || closing; });
        if (queue.empty()) return;
        s = std::move(queue.front());
        queue.pop_front();
      }
      space.notify_all();
      std::visit([&](auto& x) { write(x); }, s);
    }
  }
};

Recorder::Recorder(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Recorder::~Recorder() {
  if (impl_ && impl_->writer.joinable()) {
    {
      std::lock_guard<std::mutex> lock(impl_->mu);
      impl_->closing = true;
    }
    impl_->cv.notify_all();
    impl_->space.notify_all();
    impl_->writer.join();
  }
}

Result<std::unique_ptr<Recorder>> Recorder::create(const Device& device, RecordOptions options) {
  auto impl = std::make_unique<Impl>();
  impl->identity = device.identity();
  const auto streams = device.streams();
  if (streams.empty()) return make_error("record.input", "the device offers no streams");
  if (options.queue_capacity == 0) return make_error("record.input", "queue_capacity must be at least 1");
  if (options.time_base == TimeBase::Device) {
    for (const auto& s : streams) {
      if (!known_clock(s.device_clock) || s.device_clock != streams.front().device_clock) {
        return make_error("record.time_base",
                          "device time base needs every stream on one known clock; stream '" + s.name + "' is on '" +
                              (s.device_clock.empty() ? std::string("unknown") : s.device_clock) + "', stream '" + streams.front().name +
                              "' on '" + streams.front().device_clock + "'. Record on host receive time instead.");
      }
    }
  }
  std::error_code ec;
  if (options.out_dir.empty()) return make_error("record.output", "no output directory");
  if (fs::exists(options.out_dir, ec) && !fs::is_empty(options.out_dir, ec)) {
    return make_error("record.output", options.out_dir.string() + " exists and is not empty");
  }
  impl->mav0 = options.out_dir / "mav0";
  for (const auto& s : streams) {
    if (s.name.empty() || s.name.find('/') != std::string::npos || s.name == "." || s.name == "..") {
      return make_error("record.input", "invalid stream name '" + s.name + "'");
    }
    if (s.kind != "images" && s.kind != "imu" && s.kind != "lidar") {
      return make_error("record.input", "stream '" + s.name + "' has unsupported kind '" + s.kind + "'");
    }
    if ((s.kind == "imu") != (s.name.rfind("imu", 0) == 0)) {  // the ASL reader tells IMU streams by name
      return make_error("record.input", "stream '" + s.name + "': IMU streams, and only they, are named imu*");
    }
    if (impl->streams.count(s.name)) return make_error("record.input", "duplicate stream '" + s.name + "'");
    fs::create_directories(impl->mav0 / s.name / (s.kind == "imu" ? "" : "data"), ec);
    if (ec) return make_error("record.output", "cannot create " + (impl->mav0 / s.name).string() + ": " + ec.message());
    auto& st = impl->streams[s.name];
    st.desc = s;
    st.csv.open(impl->mav0 / s.name / "data.csv");
    st.stamps.open(impl->mav0 / s.name / "device_stamps.csv");
    if (!st.csv || !st.stamps) return make_error("record.output", "cannot write in " + (impl->mav0 / s.name).string());
    st.csv << (s.kind == "imu" ? "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                                 "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
                               : "#timestamp [ns],filename\n");
    st.stamps << "#written [ns] (data.csv),device [ns] (empty: none reported),host receive [ns] (steady clock)\n";
  }
  impl->opt = std::move(options);
  impl->settings = device.settings_snapshot();
  impl->anchor_steady = steady_now_ns();
  impl->anchor_utc = utc_now_ns();
  impl->started_utc = utc_now_iso8601();
  Impl* p = impl.get();
  impl->writer = std::thread([p] { p->run(); });
  return std::unique_ptr<Recorder>(new Recorder(std::move(impl)));
}

void Recorder::image(ImageSample s) {
  if (impl_->admit(s.stream, "images")) impl_->push(std::move(s));
}
void Recorder::imu(ImuSample s) {
  if (impl_->admit(s.stream, "imu")) impl_->push(std::move(s));
}
void Recorder::cloud(CloudSample s) {
  if (impl_->admit(s.stream, "lidar")) impl_->push(std::move(s));
}

Result<RecordSummary> Recorder::finish() {
  auto& im = *impl_;
  if (im.finished) return make_error("record.state", "finish() was already called");
  {
    std::lock_guard<std::mutex> lock(im.mu);
    im.closing = true;
  }
  im.cv.notify_all();
  im.space.notify_all();
  if (im.writer.joinable()) im.writer.join();
  im.finished = true;
  RecordSummary sum;
  sum.out_dir = im.opt.out_dir;
  Json streams = Json::array();
  for (auto& [name, s] : im.streams) {
    s.csv.close();
    s.stamps.close();
    sum.streams[name] = s.counts;
    streams.push_back({{"name", name},
                       {"kind", s.desc.kind},
                       {"nominal_rate_hz", s.desc.nominal_rate_hz},
                       {"device_clock", known_clock(s.desc.device_clock) ? s.desc.device_clock : "unknown"},
                       {"device_stamps", "mav0/" + name + "/device_stamps.csv"},
                       {"received", s.counts.received},
                       {"written", s.counts.written},
                       {"dropped_queue", s.counts.dropped_queue},
                       {"dropped_time", s.counts.dropped_time}});
  }
  Json time_base;
  if (im.opt.time_base == TimeBase::HostReceive) {
    time_base = {{"data_csv", "host_receive"},
                 {"clock_domain", "host_receive_utc"},
                 {"description", "host receive time (steady clock) + (UTC - steady clock) at the start; one base for every "
                                 "stream. Includes each device's transport latency and its jitter; device timestamps are in "
                                 "device_stamps.csv."},
                 {"anchor_steady_ns", im.anchor_steady},
                 {"anchor_utc_ns", im.anchor_utc}};
  } else {
    time_base = {{"data_csv", "device"},
                 {"clock_domain", im.streams.begin()->second.desc.device_clock},
                 {"description", "the devices' own timestamps; every stream declared this clock"}};
  }
  const Json manifest = {{"schema", "mscal.capture/1"},
                         {"software", {{"name", im.opt.software}, {"version", kVersion}}},
                         {"started_utc", im.started_utc},
                         {"finished_utc", utc_now_iso8601()},
                         {"device",
                          {{"adapter", im.identity.adapter},
                           {"vendor", im.identity.vendor},
                           {"model", im.identity.model},
                           {"serial", im.identity.serial},
                           {"firmware", im.identity.firmware},
                           {"transport", im.identity.transport}}},
                         {"settings_snapshot", im.settings},
                         {"time_base", time_base},
                         {"queue_capacity", im.opt.queue_capacity},
                         {"streams", streams},
                         {"dropped_total", sum.dropped()},
                         {"error", im.error}};
  MSCAL_TRY(write_file_atomic(im.opt.out_dir / "capture.json", manifest.dump(2) + "\n"));
  if (!im.error.empty()) return make_error("record.write", im.error);
  return sum;
}

}  // namespace mscal::devices

#include "mscal/devices/recorder.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <cstdint>
#include <future>
#include <functional>
#include <mutex>
#include <thread>
#include <variant>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/time.hpp"
#include "mscal/core/version.hpp"
#include "mscal/data/pixel_format.hpp"
#include "mscal/data/stamp_gaps.hpp"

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

std::string host_name() {
  char h[256] = {0};
  return ::gethostname(h, sizeof(h) - 1) == 0 ? std::string(h) : std::string();
}

struct StreamState {
  StreamDesc desc;
  StreamCounts counts;
  data::StampGaps gaps;  // images and scans
  std::int64_t last = 0;
  bool any = false;
  std::ofstream csv, stamps;
};

}  // namespace

std::size_t RecordSummary::dropped() const {
  std::size_t n = 0;
  for (const auto& [name, c] : streams) n += c.dropped_queue + c.dropped_time + c.dropped_stopped;
  return n;
}

struct Recorder::Impl {
  RecordOptions opt;
  DeviceIdentity identity;
  Json settings;
  std::optional<Json> report;  // of a source that gives one: then the manifest is mscal.capture/6
  std::int64_t anchor_steady = 0, anchor_utc = 0;
  std::string started_utc;
  fs::path mav0;
  std::map<std::string, StreamState> streams;
  mutable std::mutex mu;
  std::condition_variable cv, space;
  std::deque<Sample> queue;
  int lock_fd = -1;  // mav0/ directory, flock(LOCK_EX) while recording
  std::size_t queued_bytes = 0;
  bool closing = false, finished = false;
  // Image files are encoded and written on `encoders` threads (PNG encoding of a multi-megapixel frame takes
  // longer than a 20 Hz frame period on one core); their rows are committed in arrival order by the writer.
  struct Pending {
    StreamState* s = nullptr;
    std::int64_t t = 0;
    Stamp stamp;
    std::string row;
    std::future<std::string> done;  // empty: written; else the error
  };
  std::deque<Pending> pending;
  std::vector<std::thread> encoders;
  std::deque<std::function<void()>> jobs;
  std::mutex jmu;
  std::condition_variable jcv;
  bool jstop = false;
  std::atomic<bool> halted{false};  // stopped admitting samples (guard or error)
  std::string error;        // first write error
  std::string stop_reason;  // free-space guard
  std::thread writer;
  std::chrono::steady_clock::time_point last_flush = std::chrono::steady_clock::now();

  bool admit(const std::string& stream, const char* kind, std::size_t bytes, const Stamp& stamp) {
    std::unique_lock<std::mutex> lock(mu);
    auto it = streams.find(stream);
    if (it == streams.end() || it->second.desc.kind != kind || closing) return false;
    ++it->second.counts.received;
    if (it->second.desc.kind != "imu") it->second.gaps.add(stamp.device_ns);
    if (halted) {
      ++it->second.counts.dropped_stopped;
      return false;
    }
    // Bounded by samples and, for images and scans, by bytes (frames of several MB each must not exhaust the memory).
    const bool large = it->second.desc.kind != "imu";
    auto full = [&] {
      return queue.size() >= opt.queue_capacity || (large && !queue.empty() && queued_bytes + bytes > opt.max_queue_bytes);
    };
    if (opt.wait_when_full) space.wait(lock, [&] { return !full() || closing || halted; });
    if (halted) {
      ++it->second.counts.dropped_stopped;
      return false;
    }
    if (full() || closing) {
      ++it->second.counts.dropped_queue;
      return false;
    }
    queued_bytes += bytes;  // reserved here, pushed next
    return true;
  }
  void push(Sample s) {
    {
      std::lock_guard<std::mutex> lock(mu);
      queue.push_back(std::move(s));
    }
    cv.notify_one();
  }
  static std::size_t bytes_of(const Sample& s) {
    if (const auto* im = std::get_if<ImageSample>(&s)) return im->data.size();
    if (const auto* c = std::get_if<CloudSample>(&s)) return c->points.size() * 16 + c->time_s.size() * 4;
    return 64;
  }

  // The data.csv time of a sample, or nullopt when it has none in this time base.
  std::optional<std::int64_t> written_time(const Stamp& st) const {
    if (opt.time_base == TimeBase::Device) return st.device_ns;
    return st.host_ns - anchor_steady + anchor_utc;
  }

  // The first write error stops the recording: nothing after a hole is written. `sample`: the error lost the
  // sample being written (counted); a failed flush or close loses buffered rows already counted, which
  // `mscal record recover` recounts from the files.
  void fail(StreamState& s, const std::string& what, bool sample = true) {
    {
      std::lock_guard<std::mutex> lock(mu);
      if (sample) ++s.counts.write_errors;
      if (error.empty()) error = what;
    }
    halted = true;
    space.notify_all();
  }

  // Time order; returns the written time when the sample is to be written.
  std::optional<std::int64_t> accept(StreamState& s, const Stamp& st) {
    if (halted) {
      std::lock_guard<std::mutex> lock(mu);
      ++s.counts.dropped_stopped;
      return std::nullopt;
    }
    const auto t = written_time(st);
    std::lock_guard<std::mutex> lock(mu);
    if (!t || (s.any && *t <= s.last)) {
      ++s.counts.dropped_time;
      return std::nullopt;
    }
    s.last = *t, s.any = true;  // the order is decided here; a sample that then fails stops the recording
    return t;
  }
  // The rows of a written sample; counted as written only when both rows are in the streams.
  void rows(StreamState& s, std::int64_t t, const Stamp& st, const std::string& csv_row) {
    s.csv << csv_row;
    s.stamps << t << ',' << (st.device_ns ? std::to_string(*st.device_ns) : std::string()) << ',' << st.host_ns << '\n';
    if (!s.csv || !s.stamps) return fail(s, "cannot write the rows of stream " + s.desc.name + " (disk full or file error)");
    std::lock_guard<std::mutex> lock(mu);
    ++s.counts.written;
  }

  // Encodes / writes one image file; "" when written, else the error.
  static std::string encode(ImageSample& x, const fs::path& file, int png_compression, const std::string& stated) {
    const auto want = data::parse_pixel_format(stated);
    if (x.encoding == "png" || x.encoding == "jpeg") {
      // A PNG states its bit depth and colour type in its header (bytes 24, 25; type 0 = gray): enough to see that a
      // file cannot be a frame of the stated mosaic or mono format.
      if (want && want->channels == 1 && x.encoding == "png" &&
          (x.data.size() < 26 || x.data[25] != 0 || x.data[24] != 8 * want->bytes_per_value())) {
        return "image of stream " + x.stream + ": a PNG that is not " + stated + " (the stream's pixel format)";
      }
      std::ofstream f(file, std::ios::binary);
      f.write(reinterpret_cast<const char*>(x.data.data()), static_cast<std::streamsize>(x.data.size()));
      f.close();
      return f ? std::string() : "cannot write " + file.string() + " (disk full or file error)";
    }
    const auto f = data::parse_pixel_format(x.encoding);
    if (f && (stated.empty() ? !f->plain() : x.encoding != stated)) {
      return "image of stream " + x.stream + ": a " + x.encoding + " frame, but the stream's pixel format is " +
             (stated.empty() ? std::string("not stated") : stated);
    }
    const int type = !f ? -1 : CV_MAKETYPE(f->bits > 8 ? CV_16U : CV_8U, f->channels);
    const std::size_t bytes = !f ? 0 : static_cast<std::size_t>(x.width) * static_cast<std::size_t>(x.height) *
                                           static_cast<std::size_t>(f->channels * f->bytes_per_value());
    if (type < 0 || x.width <= 0 || x.height <= 0 || x.data.size() != bytes) {
      return "image of stream " + x.stream + ": unsupported encoding '" + x.encoding + "' or wrong size";
    }
    cv::Mat img(x.height, x.width, type, x.data.data());
    cv::Mat out = img;
    if (x.encoding == "rgb8") cv::cvtColor(img, out, cv::COLOR_RGB2BGR);
    try {
      const bool ok = png_compression < 0 ? cv::imwrite(file.string(), out)
                                          : cv::imwrite(file.string(), out, {cv::IMWRITE_PNG_COMPRESSION, png_compression});
      if (ok) return {};
    } catch (const cv::Exception&) {
    }
    return "cannot write " + file.string() + " (disk full or file error)";
  }
  void write(ImageSample& x) {
    auto& s = streams.at(x.stream);
    const auto t = accept(s, x.stamp);
    if (!t) return;
    const std::string name = std::to_string(*t) + (x.encoding == "jpeg" ? ".jpg" : ".png");
    Pending p{&s, *t, x.stamp, std::to_string(*t) + ',' + name + '\n', {}};
    auto task = std::make_shared<std::packaged_task<std::string()>>(
        [img = std::move(x), file = mav0 / s.desc.name / "data" / name, level = opt.png_compression,
         stated = s.desc.pixel_format]() mutable { return encode(img, file, level, stated);
        });
    p.done = task->get_future();
    {
      std::lock_guard<std::mutex> lock(jmu);
      jobs.emplace_back([task] { (*task)(); });
    }
    jcv.notify_one();
    pending.push_back(std::move(p));
    while (pending.size() > 2 * encoders.size()) commit(true, 1);
  }
  bool has_error() const {
    std::lock_guard<std::mutex> lock(mu);
    return !error.empty();
  }
  // Commits encoded images in arrival order: all that are done (wait: up to `n`, waiting for each). After a write
  // error nothing more is committed (the images already encoded count as dropped after the stop).
  void commit(bool wait, std::size_t n = SIZE_MAX) {
    while (!pending.empty() && n > 0) {
      auto& p = pending.front();
      if (!wait && p.done.wait_for(std::chrono::seconds(0)) != std::future_status::ready) break;
      const std::string err = p.done.get();
      if (has_error()) {
        std::lock_guard<std::mutex> lock(mu);
        ++p.s->counts.dropped_stopped;
      } else if (!err.empty()) {
        fail(*p.s, err);
      } else {
        rows(*p.s, p.t, p.stamp, p.row);
      }
      pending.pop_front();
      --n;
    }
  }
  void encoder_loop() {
    for (;;) {
      std::function<void()> job;
      {
        std::unique_lock<std::mutex> lock(jmu);
        jcv.wait(lock, [&] { return jstop || !jobs.empty(); });
        if (jobs.empty()) return;
        job = std::move(jobs.front());
        jobs.pop_front();
      }
      job();
    }
  }
  void start_encoders(std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) encoders.emplace_back([this] { encoder_loop(); });
  }
  void stop_encoders() {
    {
      std::lock_guard<std::mutex> lock(jmu);
      jstop = true;
    }
    jcv.notify_all();
    for (auto& t : encoders) {
      if (t.joinable()) t.join();
    }
  }
  void write(ImuSample& x) {
    auto& s = streams.at(x.stream);
    const auto t = accept(s, x.stamp);
    if (!t) return;
    char b[256];
    std::snprintf(b, sizeof(b), "%lld,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", static_cast<long long>(*t), x.gyro[0], x.gyro[1],
                  x.gyro[2], x.accel[0], x.accel[1], x.accel[2]);
    rows(s, *t, x.stamp, b);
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
    f.close();
    if (!f) return fail(s, "cannot write " + name + " (disk full or file error)");
    rows(s, *t, x.stamp, std::to_string(*t) + ',' + name + '\n');
  }

  static std::optional<std::size_t> missing(const StreamState& s) {
    const auto m = s.gaps.count();
    return m ? std::optional(m->missing) : std::nullopt;
  }

  Json stream_json() const {
    Json out = Json::array();
    for (const auto& [name, s] : streams) {
      out.push_back({{"name", name},
                     {"kind", s.desc.kind},
                     {"nominal_rate_hz", s.desc.nominal_rate_hz},
                     {"device_clock", known_clock(s.desc.device_clock) ? s.desc.device_clock : "unknown"},
                     {"device_stamps", "mav0/" + name + "/device_stamps.csv"},
                     {"received", s.counts.received},
                     {"written", s.counts.written},
                     {"dropped_queue", s.counts.dropped_queue},
                     {"dropped_time", s.counts.dropped_time},
                     {"dropped_stopped", s.counts.dropped_stopped},
                     {"lost_transport", s.counts.lost_transport ? Json(*s.counts.lost_transport) : Json()},
                     {"missing_by_stamps", missing(s) ? Json(*missing(s)) : Json()},
                     {"write_errors", s.counts.write_errors}});
      if (s.desc.kind == "images") {
        out.back()["pixel_format"] = s.desc.pixel_format.empty() ? "unknown" : s.desc.pixel_format;
        if (!s.desc.source_pixel_format.empty()) out.back()["source_pixel_format"] = s.desc.source_pixel_format;
      }
    }
    return out;
  }
  Json manifest(const std::string& state, const std::string& finished_utc) const {
    std::lock_guard<std::mutex> lock(mu);
    Json time_base;
    if (opt.time_base == TimeBase::HostReceive) {
      time_base = {{"data_csv", "host_receive"},
                   {"clock_domain", "host_receive_utc"},
                   {"description", "host receive time (steady clock) + (UTC - steady clock) at the start; one base for every "
                                   "stream. Includes each device's transport latency and its jitter; device timestamps are in "
                                   "device_stamps.csv."},
                   {"anchor_steady_ns", anchor_steady},
                   {"anchor_utc_ns", anchor_utc}};
    } else {
      time_base = {{"data_csv", "device"},
                   {"clock_domain", streams.begin()->second.desc.device_clock},
                   {"description", "the devices' own timestamps; every stream declared this clock"}};
    }
    std::size_t dropped = 0;
    for (const auto& [name, s] : streams) dropped += s.counts.dropped_queue + s.counts.dropped_time + s.counts.dropped_stopped;
    Json m = {{"schema", report ? "mscal.capture/6" : "mscal.capture/5"},
            {"state", state},
            {"stop_reason", !error.empty() ? error : stop_reason},
            {"software", {{"name", opt.software}, {"version", kVersion}}},
            {"started_utc", started_utc},
            {"finished_utc", finished_utc},
            {"device",
             {{"adapter", identity.adapter},
              {"vendor", identity.vendor},
              {"model", identity.model},
              {"serial", identity.serial},
              {"firmware", identity.firmware},
              {"transport", identity.transport}}},
            {"settings_snapshot", settings},
            {"time_base", time_base},
            {"queue_capacity", opt.queue_capacity},
            {"flush_interval_s", opt.flush_interval_s},
            {"min_free_bytes", opt.min_free_bytes},
            {"streams", stream_json()},
            {"dropped_total", dropped},
            {"error", error},
            {"writer", {{"pid", static_cast<long long>(::getpid())}, {"host", host_name()}}}};
    if (report) m["device_report"] = *report;
    return m;
  }

  // Below the free-space limit the recording stops cleanly (not on a write error later).
  std::optional<std::uint64_t> free_bytes() const {
    if (opt.free_space) return opt.free_space(opt.out_dir);
    std::error_code ec;
    const auto sp = fs::space(opt.out_dir, ec);
    if (ec) return std::nullopt;
    return sp.available;
  }
  void check_space() {
    const auto avail = free_bytes();
    if (avail && *avail < opt.min_free_bytes) {
      {
        std::lock_guard<std::mutex> lock(mu);
        if (stop_reason.empty()) {
          stop_reason = "free space " + std::to_string(*avail >> 20) + " MiB below the limit " +
                        std::to_string(opt.min_free_bytes >> 20) + " MiB on the output file system";
        }
      }
      halted = true;
      space.notify_all();
    }
  }
  // Flush the rows, check the free space, rewrite the manifest (state recording): the most a crash loses.
  void flush() {
    commit(false);
    for (auto& [name, s] : streams) {
      if (!s.csv || !s.stamps) continue;  // already failed
      s.csv.flush();
      s.stamps.flush();
      if (!s.csv || !s.stamps) fail(s, "cannot write the rows of stream " + name + " (disk full or file error)", false);
      // To the disk, not only the page cache: a power loss then loses at most what came after this flush.
      for (const char* f : {"data.csv", "device_stamps.csv"}) {
        const int fd = ::open((mav0 / name / f).c_str(), O_RDONLY | O_CLOEXEC);
        if (fd >= 0) {
          (void)::fdatasync(fd);
          ::close(fd);
        }
      }
    }
    check_space();
    (void)write_file_atomic(opt.out_dir / "capture.json", manifest("recording", "").dump(2) + "\n");
    last_flush = std::chrono::steady_clock::now();
  }

  void run() {
    const auto interval = std::chrono::duration<double>(std::max(0.05, opt.flush_interval_s));
    for (;;) {
      Sample s;
      bool have = false;
      {
        std::unique_lock<std::mutex> lock(mu);
        // Images being encoded: wake soon to commit their rows; otherwise at the flush interval.
        const auto wait = pending.empty() ? std::chrono::duration_cast<std::chrono::milliseconds>(interval) : std::chrono::milliseconds(5);
        cv.wait_for(lock, wait, [&] { return !queue.empty() || closing; });
        if (!queue.empty()) {
          s = std::move(queue.front());
          queue.pop_front();
          queued_bytes -= std::min(queued_bytes, bytes_of(s));
          have = true;
        } else if (closing) {
          break;
        }
      }
      if (have) {
        space.notify_all();
        std::visit([&](auto& x) { write(x); }, s);
      }
      commit(false);
      if (std::chrono::steady_clock::now() - last_flush >= interval) flush();
    }
    commit(true);
    stop_encoders();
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
  if (impl_ && impl_->lock_fd >= 0) ::close(impl_->lock_fd);  // releases the flock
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
    if (s.kind == "images" && !s.pixel_format.empty() && !data::parse_pixel_format(s.pixel_format)) {
      return make_error("record.input", "stream '" + s.name + "': unknown pixel format '" + s.pixel_format + "'");
    }
    fs::create_directories(impl->mav0 / s.name / (s.kind == "imu" ? "" : "data"), ec);
    if (ec) return make_error("record.output", "cannot create " + (impl->mav0 / s.name).string() + ": " + ec.message());
    auto& st = impl->streams[s.name];
    st.desc = s;
    st.csv.open(impl->mav0 / s.name / "data.csv");
    st.stamps.open(impl->mav0 / s.name / "device_stamps.csv");
    if (!st.csv || !st.stamps) return make_error("record.output", "cannot write in " + (impl->mav0 / s.name).string());
    if (s.kind == "images" && !s.pixel_format.empty()) {  // before any image: readers convert by it
      MSCAL_TRY(write_file_atomic(impl->mav0 / s.name / "sensor.yaml",
                                  "sensor_type: camera\npixel_format: " + s.pixel_format + "\n" +
                                      (s.source_pixel_format.empty() ? std::string() : "source_pixel_format: " + s.source_pixel_format + "\n")));
    }
    st.csv << (s.kind == "imu" ? "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                                 "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n"
                               : "#timestamp [ns],filename\n");
    st.stamps << "#written [ns] (data.csv),device [ns] (empty: none reported),host receive [ns] (steady clock)\n";
  }
  impl->opt = std::move(options);
  impl->settings = device.settings_snapshot();
  impl->report = device.end_report();
  impl->anchor_steady = steady_now_ns();
  impl->anchor_utc = utc_now_ns();
  impl->started_utc = utc_now_iso8601();
  if (!(impl->opt.flush_interval_s > 0)) return make_error("record.input", "flush_interval_s must be > 0");
  {  // Refuse to start below the free-space limit; the manifest exists from the start (state recording).
    const auto avail = impl->free_bytes();
    if (avail && *avail < impl->opt.min_free_bytes) {
      return make_error("record.space", "only " + std::to_string(*avail >> 20) + " MiB free on the output file system (limit " +
                                            std::to_string(impl->opt.min_free_bytes >> 20) + " MiB)");
    }
  }
  // Held for the recording's lifetime: tells a recording in progress from an interrupted one (recording_check).
  impl->lock_fd = ::open(impl->mav0.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (impl->lock_fd < 0 || ::flock(impl->lock_fd, LOCK_EX | LOCK_NB) != 0) {
    return make_error("record.output", impl->mav0.string() + " is locked by another recording");
  }
  MSCAL_TRY(write_file_atomic(impl->opt.out_dir / "capture.json", impl->manifest("recording", "").dump(2) + "\n"));
  Impl* p = impl.get();
  std::size_t n_enc = impl->opt.encoder_threads;
  if (n_enc == 0) n_enc = std::clamp<std::size_t>(std::thread::hardware_concurrency() / 2, 1, 4);
  impl->start_encoders(n_enc);
  impl->writer = std::thread([p] { p->run(); });
  return std::unique_ptr<Recorder>(new Recorder(std::move(impl)));
}

void Recorder::image(ImageSample s) {
  if (impl_->admit(s.stream, "images", s.data.size(), s.stamp)) impl_->push(std::move(s));
}
void Recorder::imu(ImuSample s) {
  if (impl_->admit(s.stream, "imu", 64, s.stamp)) impl_->push(std::move(s));
}
void Recorder::cloud(CloudSample s) {
  const std::size_t bytes = s.points.size() * 16 + s.time_s.size() * 4;
  if (impl_->admit(s.stream, "lidar", bytes, s.stamp)) impl_->push(std::move(s));
}

void Recorder::lost(const std::string& stream, std::size_t total) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (auto it = impl_->streams.find(stream); it != impl_->streams.end()) it->second.counts.lost_transport = total;
}

void Recorder::ends_early(const std::string& reason) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->stop_reason.empty()) impl_->stop_reason = reason;
}

void Recorder::device_report(const std::optional<Json>& report) {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->report && report) impl_->report = report;
}

bool Recorder::stopped() const { return impl_->halted.load(); }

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
  for (auto& [name, s] : im.streams) {
    const bool was_ok = s.csv && s.stamps;
    s.csv.close();
    s.stamps.close();
    if (was_ok && (!s.csv || !s.stamps)) im.fail(s, "cannot write the rows of stream " + name + " (disk full or file error)", false);
  }
  RecordSummary sum;
  sum.out_dir = im.opt.out_dir;
  for (const auto& [name, s] : im.streams) sum.streams[name] = s.counts, sum.streams[name].missing_by_stamps = Impl::missing(s);
  sum.device_report = im.report.value_or(Json());
  sum.state = !im.error.empty() ? "failed" : !im.stop_reason.empty() ? "stopped" : "complete";
  sum.stop_reason = !im.error.empty() ? im.error : im.stop_reason;
  const Status written = write_file_atomic(im.opt.out_dir / "capture.json", im.manifest(sum.state, utc_now_iso8601()).dump(2) + "\n");
  if (im.lock_fd >= 0) {
    ::close(im.lock_fd);  // the recording has ended: releases the flock
    im.lock_fd = -1;
  }
  MSCAL_TRY(written);
  if (!im.error.empty()) return make_error("record.write", im.error);
  return sum;
}

}  // namespace mscal::devices

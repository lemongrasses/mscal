#include "mscal/devices/sources.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <iterator>
#include <mutex>
#include <optional>
#include <random>
#include <thread>
#include <unordered_map>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/pixel_format.hpp"

namespace mscal::devices {
namespace {

std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Shared thread handling of the finite sources: run() delivers until done or stopped.
class ThreadedDevice : public Device {
 public:
  ~ThreadedDevice() override { stop(); }
  Status start(StreamSink& sink) override {
    if (thread_.joinable()) return make_error("device.state", "already started");
    stopping_ = false;
    {
      std::lock_guard<std::mutex> lock(mu_);
      done_ = false;
    }
    thread_ = std::thread([this, &sink] {
      run(sink);
      {
        std::lock_guard<std::mutex> lock(mu_);
        done_ = true;
      }
      cv_.notify_all();
    });
    return ok_status();
  }
  void stop() override {
    stopping_ = true;
    if (thread_.joinable()) thread_.join();
  }
  bool wait_finished(double timeout_s) override {
    std::unique_lock<std::mutex> lock(mu_);
    return cv_.wait_for(lock, std::chrono::duration<double>(timeout_s), [&] { return done_; });
  }

 protected:
  virtual void run(StreamSink& sink) = 0;
  std::atomic<bool> stopping_{false};

 private:
  std::thread thread_;
  std::mutex mu_;
  std::condition_variable cv_;
  bool done_ = false;
};

// ---------------------------------------------------------------- replay

struct ReplayEvent {
  std::int64_t t = 0;   // dataset time [ns] (0: unknown)
  int kind = 0;         // 0 image, 1 imu, 2 cloud
  std::size_t stream = 0, index = 0;
  std::int64_t host_rel = 0;  // simulated clocks, recorded stamps: host receive time since the start
  std::optional<std::int64_t> device{};  // and the device stamp
};

class ReplayDevice final : public ThreadedDevice {
 public:
  ReplayDevice(std::unique_ptr<data::DatasetReader> reader, fs::path path, ReplayOptions opt)
      : reader_(std::move(reader)), path_(std::move(path)), opt_(std::move(opt)) {}

  Status load() {
    if (opt_.recorded_stamps && !opt_.clocks.empty()) return make_error("device.replay", "a replay has the recorded stamps or simulated clocks, not both");
    const std::string clock = "dataset:" + path_.filename().string();
    for (const auto& si : reader_->streams()) {
      if (si.kind != "images" && si.kind != "imu" && si.kind != "lidar") continue;
      if (!opt_.streams.empty() && std::find(opt_.streams.begin(), opt_.streams.end(), si.name) == opt_.streams.end()) continue;
      const std::size_t k = streams_.size();
      StreamDesc d{si.name, si.kind, 0, opt_.clocks.count(si.name) ? "simulated:" + si.name : clock};
      if (si.kind == "images") {
        auto f = reader_->image_frames(si.name);
        if (!f.ok()) return f.error();
        for (std::size_t i = 0; i < f.value().size(); ++i) events_.push_back({f.value()[i].timestamp_ns, 0, k, i});
        images_[k] = f.value();
        d.pixel_format = si.details.value("pixel_format", std::string());
        if (si.details.contains("sensor_yaml")) d.source_pixel_format = si.details["sensor_yaml"].value("source_pixel_format", std::string());
      } else if (si.kind == "imu") {
        auto c = reader_->read_imu(si.name, {-1, 0, 1, 2, 3, 4, 5});
        if (!c.ok()) return c.error();
        for (std::size_t i = 0; i < c.value().count; ++i) {
          const auto t = c.value().origin_ns + static_cast<std::int64_t>(std::llround(c.value().columns[0][i] * 1e9));
          events_.push_back({c.value().origin_ns ? t : 0, 1, k, i});
        }
        imu_[k] = std::move(c).value();
      } else {
        auto f = reader_->cloud_frames(si.name);
        if (!f.ok()) return f.error();
        for (std::size_t i = 0; i < f.value().size(); ++i) events_.push_back({f.value()[i].timestamp_ns, 2, k, i});
        clouds_[k] = f.value();
      }
      streams_.push_back(d);
    }
    if (streams_.empty()) return make_error("device.replay", "no image, IMU or LiDAR stream in " + path_.string());
    for (const auto& [name, c] : opt_.clocks) {
      if (std::none_of(streams_.begin(), streams_.end(), [&](const StreamDesc& d) { return d.name == name; })) {
        return make_error("device.replay", "simulated clock for '" + name + "': no such stream in " + path_.string());
      }
    }
    std::stable_sort(events_.begin(), events_.end(), [](const ReplayEvent& a, const ReplayEvent& b) { return a.t < b.t; });
    if (!opt_.clocks.empty()) simulate_clocks();
    if (opt_.recorded_stamps) take_recorded_stamps();
    for (auto& d : streams_) {
      std::size_t n = 0;
      std::int64_t first = 0, last = 0;
      for (const auto& e : events_) {
        if (streams_[e.stream].name != d.name || e.t == 0) continue;
        if (n++ == 0) first = e.t;
        last = e.t;
      }
      if (n > 1 && last > first) d.nominal_rate_hz = static_cast<double>(n - 1) / (static_cast<double>(last - first) * 1e-9);
    }
    return ok_status();
  }

  DeviceIdentity identity() const override {
    return {"replay", "", reader_->reader_id(), path_.filename().string(), "", "file"};
  }
  std::vector<StreamDesc> streams() const override { return streams_; }
  Status open() override { return ok_status(); }
  Json settings_snapshot() const override {
    Json out = {{"source", path_.string()}, {"reader", reader_->reader_id()}, {"time_base", reader_->time_base()}, {"speed", opt_.speed}};
    for (const auto& [name, c] : opt_.clocks) {
      out["simulated_clocks"][name] = {{"offset_s", c.offset_s}, {"drift_ppm", c.drift_ppm}, {"jitter_s", c.jitter_s},
                                       {"latency_s", c.latency_s}, {"latency_jitter_s", c.latency_jitter_s}};
    }
    if (!opt_.clocks.empty()) out["seed"] = opt_.seed;
    if (opt_.recorded_stamps) out["recorded_stamps"] = simulated_;
    return out;
  }

 protected:
  // Simulated clocks: each event's host receive time (relative to the start) and device stamp; events in host order.
  void simulate_clocks() {
    std::mt19937 rng(opt_.seed);
    std::normal_distribution<double> normal(0.0, 1.0);
    std::int64_t first = 0;
    for (const auto& e : events_) {
      if (e.t != 0) {
        first = e.t;
        break;
      }
    }
    std::map<std::size_t, std::int64_t> prev;
    for (auto& e : events_) {
      if (e.t == 0) continue;
      const double t = static_cast<double>(e.t - first) * 1e-9;
      const auto it = opt_.clocks.find(streams_[e.stream].name);
      if (it == opt_.clocks.end()) {
        e.host_rel = e.t - first;
        e.device = e.t;
        continue;
      }
      const auto& c = it->second;
      const auto host = static_cast<std::int64_t>(std::llround((t + c.latency_s + std::abs(normal(rng)) * c.latency_jitter_s) * 1e9));
      e.host_rel = std::max(host, prev.count(e.stream) ? prev[e.stream] + 1 : host);  // a transport keeps its order
      prev[e.stream] = e.host_rel;
      e.device = std::llround((c.offset_s + t * (1.0 + c.drift_ppm * 1e-6) + normal(rng) * c.jitter_s) * 1e9);
    }
    std::stable_sort(events_.begin(), events_.end(), [](const ReplayEvent& a, const ReplayEvent& b) { return a.host_rel < b.host_rel; });
    simulated_ = true;
  }

  // The events are in the order they arrived in already.
  void take_recorded_stamps() {
    const auto first = std::find_if(events_.begin(), events_.end(), [](const ReplayEvent& e) { return e.t != 0; });
    if (first == events_.end()) return;
    const std::int64_t t0 = first->t;
    std::vector<std::optional<std::unordered_map<std::int64_t, std::optional<std::int64_t>>>> stamps;
    for (auto& d : streams_) {
      stamps.push_back(reader_->device_stamps(d.name));
      if (stamps.back()) d.device_clock = "unknown", simulated_ = true;  // no longer the dataset's time
    }
    if (!simulated_) return;
    for (auto& e : events_) {
      if (e.t == 0) continue;
      e.host_rel = e.t - t0;
      const auto& s = stamps[e.stream];
      if (!s) {
        e.device = e.t;
      } else if (const auto it = s->find(e.t); it != s->end()) {
        e.device = it->second;
      }
    }
  }

  void run(StreamSink& sink) override {
    const std::int64_t start = steady_now_ns();
    std::int64_t t0 = 0;
    for (const auto& e : events_) {
      if (stopping_) return;
      if (opt_.speed > 0 && e.t != 0) {
        if (t0 == 0) t0 = e.t;
        const auto rel = simulated_ ? e.host_rel : e.t - t0;
        const auto due = start + static_cast<std::int64_t>(static_cast<double>(rel) / opt_.speed);
        while (!stopping_ && steady_now_ns() < due) {
          std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<std::int64_t>(due - steady_now_ns(), 5'000'000)));
        }
      }
      Stamp st;
      st.host_ns = simulated_ && e.t != 0 ? start + e.host_rel : steady_now_ns();
      if (e.t != 0) st.device_ns = simulated_ ? e.device : std::optional<std::int64_t>(e.t);
      const std::string& name = streams_[e.stream].name;
      if (e.kind == 0) emit_image(sink, name, st, images_.at(e.stream)[e.index].path);
      else if (e.kind == 1) {
        const auto& c = imu_.at(e.stream);
        ImuSample s{name, st, {c.columns[1][e.index], c.columns[2][e.index], c.columns[3][e.index]},
                    {c.columns[4][e.index], c.columns[5][e.index], c.columns[6][e.index]}};
        sink.imu(std::move(s));
      } else {
        auto c = data::read_cloud(clouds_.at(e.stream)[e.index].path);
        if (!c.ok()) continue;
        CloudSample s{name, st, std::move(c.value().points), std::move(c.value().time_s)};
        sink.cloud(std::move(s));
      }
    }
  }

 private:
  static void emit_image(StreamSink& sink, const std::string& name, const Stamp& st, const fs::path& file) {
    std::string ext = file.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    ImageSample s;
    s.stream = name;
    s.stamp = st;
    if (ext == ".png" || ext == ".jpg" || ext == ".jpeg") {  // the file as it is
      std::ifstream f(file, std::ios::binary);
      s.data.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
      s.encoding = ext == ".png" ? "png" : "jpeg";
    } else {  // other formats: decoded pixels
      const cv::Mat img = cv::imread(file.string(), cv::IMREAD_UNCHANGED);
      if (img.empty() || !img.isContinuous()) return;
      s.width = img.cols, s.height = img.rows;
      s.encoding = img.type() == CV_8UC1 ? "mono8" : img.type() == CV_16UC1 ? "mono16" : img.type() == CV_8UC3 ? "bgr8" : "";
      if (s.encoding.empty()) return;
      s.data.assign(img.data, img.data + img.total() * img.elemSize());
    }
    sink.image(std::move(s));
  }

  std::unique_ptr<data::DatasetReader> reader_;
  fs::path path_;
  ReplayOptions opt_;
  std::vector<StreamDesc> streams_;
  std::vector<ReplayEvent> events_;
  bool simulated_ = false;  // host_rel and device of the events say when each comes and with which stamp
  std::map<std::size_t, std::vector<data::ImageFrame>> images_;
  std::map<std::size_t, data::ImuColumns> imu_;
  std::map<std::size_t, std::vector<data::CloudFrame>> clouds_;
};

// ---------------------------------------------------------------- mock

struct MockEvent {
  std::int64_t host = 0;
  std::size_t stream = 0;
  double t = 0;  // true time [s]
  std::optional<std::int64_t> device;
};

class MockDevice final : public ThreadedDevice {
 public:
  explicit MockDevice(MockOptions opt) : opt_(std::move(opt)) {}

  DeviceIdentity identity() const override { return opt_.identity; }
  std::vector<StreamDesc> streams() const override {
    std::vector<StreamDesc> out;
    for (const auto& s : opt_.streams) out.push_back(s.desc);
    return out;
  }
  Status open() override { return ok_status(); }
  Json settings_snapshot() const override {
    Json streams = Json::array();
    for (const auto& s : opt_.streams) {
      streams.push_back({{"name", s.desc.name},
                         {"rate_hz", s.desc.nominal_rate_hz},
                         {"clock", {{"offset_s", s.clock.offset_s}, {"drift_ppm", s.clock.drift_ppm}, {"jitter_s", s.clock.jitter_s},
                                    {"latency_s", s.clock.latency_s}, {"latency_jitter_s", s.clock.latency_jitter_s}}},
                         {"drop_probability", s.drop_probability}});
    }
    return {{"simulated", true}, {"seed", opt_.seed}, {"duration_s", opt_.duration_s}, {"realtime", opt_.realtime}, {"streams", streams}};
  }

 protected:
  void run(StreamSink& sink) override {
    std::mt19937 rng(opt_.seed);
    std::normal_distribution<double> normal(0.0, 1.0);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    const std::int64_t start = steady_now_ns();
    std::vector<MockEvent> events;
    for (std::size_t k = 0; k < opt_.streams.size(); ++k) {
      const auto& s = opt_.streams[k];
      if (s.desc.nominal_rate_hz <= 0) continue;
      std::int64_t prev_host = 0;
      const auto n = static_cast<std::size_t>(opt_.duration_s * s.desc.nominal_rate_hz);
      for (std::size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / s.desc.nominal_rate_hz;
        if (uniform(rng) < s.drop_probability) continue;
        MockEvent e;
        e.stream = k, e.t = t;
        const double lat = s.clock.latency_s + std::abs(normal(rng)) * s.clock.latency_jitter_s;
        e.host = std::max(prev_host + 1, start + static_cast<std::int64_t>((t + lat) * 1e9));
        prev_host = e.host;
        if (!s.desc.device_clock.empty() && s.desc.device_clock != "unknown") {
          const double dev = s.clock.offset_s + t * (1.0 + s.clock.drift_ppm * 1e-6) + normal(rng) * s.clock.jitter_s;
          e.device = static_cast<std::int64_t>(std::llround(dev * 1e9));
        }
        events.push_back(e);
      }
    }
    std::stable_sort(events.begin(), events.end(), [](const MockEvent& a, const MockEvent& b) { return a.host < b.host; });
    for (const auto& e : events) {
      if (stopping_) return;
      if (opt_.realtime) {  // emit at the host receive time, as a live device would
        while (!stopping_ && steady_now_ns() < e.host) {
          std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<std::int64_t>(e.host - steady_now_ns(), 5'000'000)));
        }
        if (stopping_) return;
      }
      const auto& s = opt_.streams[e.stream];
      Stamp st{e.host, e.device};
      if (s.desc.kind == "images") {
        // Squares moving 40 px/s; in colour formats the bright ones are orange (B 60, G 140, R 220).
        const auto f = data::parse_pixel_format(s.desc.pixel_format.empty() ? "mono8" : s.desc.pixel_format).value();
        ImageSample im{s.desc.name, st, f.name, s.width, s.height, {}};
        const int bytes = f.bytes_per_value();
        im.data.resize(static_cast<std::size_t>(s.width) * static_cast<std::size_t>(s.height) * static_cast<std::size_t>(f.channels * bytes));
        const int shift = static_cast<int>(e.t * 40);
        std::size_t k = 0;
        for (int y = 0; y < s.height; ++y) {
          for (int x = 0; x < s.width; ++x) {
            const bool bright = ((x + shift) / 16 + y / 16) % 2;
            for (int c = 0; c < f.channels; ++c) {
              const char colour = f.channels == 3 ? (f.name == "rgb8" ? "rgb" : "bgr")[c]
                                  : f.bayer.empty() ? 'm'
                                                    : f.bayer[static_cast<std::size_t>((y % 2) * 2 + x % 2)];
              int v = !bright ? 30 : colour == 'b' ? 60 : colour == 'g' ? 140 : 220;
              v <<= f.bits - 8;
              im.data[k++] = static_cast<std::uint8_t>(v & 0xff);  // little endian, as every supported platform
              if (bytes == 2) im.data[k++] = static_cast<std::uint8_t>(v >> 8);
            }
          }
        }
        sink.image(std::move(im));
      } else if (s.desc.kind == "imu") {
        const double t = e.t;
        ImuSample im{s.desc.name, st,
                     {0.8 * std::sin(2 * M_PI * 0.7 * t), 0.6 * std::sin(2 * M_PI * 1.1 * t + 1), 0.9 * std::sin(2 * M_PI * 0.5 * t + 2)},
                     {0.5 * std::sin(t), 0.3 * std::cos(1.3 * t), 9.81}};
        sink.imu(std::move(im));
      } else if (s.desc.kind == "lidar") {
        CloudSample c{s.desc.name, st, {}, {}};
        for (int a = 0; a < 720; ++a) {  // a 10 x 8 m room seen from its centre, 8 beams
          const double az = a * M_PI / 360;
          const double dx = std::cos(az), dy = std::sin(az);
          const double r = std::min(std::abs(5.0 / (std::abs(dx) + 1e-9)), std::abs(4.0 / (std::abs(dy) + 1e-9)));
          for (int b = 0; b < 8; ++b) {
            const double el = (b - 3.5) * 2.0 * M_PI / 180;
            c.points.push_back({static_cast<float>(r * dx), static_cast<float>(r * dy), static_cast<float>(r * std::tan(el)), 100.f});
          }
        }
        sink.cloud(std::move(c));
      }
    }
  }

 private:
  MockOptions opt_;
};

}  // namespace

Result<std::unique_ptr<Device>> make_replay_device(const fs::path& path, const std::string& reader, ReplayOptions options) {
  auto r = data::open_reader(reader, path);
  if (!r.ok()) return r.error();
  auto dev = std::make_unique<ReplayDevice>(std::move(r).value(), path, std::move(options));
  MSCAL_TRY(dev->load());
  return std::unique_ptr<Device>(std::move(dev));
}

std::unique_ptr<Device> make_mock_device(MockOptions options) { return std::make_unique<MockDevice>(std::move(options)); }

MockOptions mock_camera_imu_rig(double duration_s, const std::string& pixel_format) {
  MockOptions o;
  o.duration_s = duration_s;
  MockStream cam;
  cam.desc = {"cam0", "images", 20, "device:camera since power-on", pixel_format};
  cam.clock = {1234.5, 0, 20e-6, 0.008, 0.001};
  MockStream imu;
  imu.desc = {"imu0", "imu", 200, "device:imu since power-on"};
  imu.clock = {87.25, 30, 2e-6, 0.002, 0.0005};
  o.streams = {cam, imu};
  return o;
}

}  // namespace mscal::devices

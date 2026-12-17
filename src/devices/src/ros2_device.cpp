#include "mscal/devices/ros2_device.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <optional>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include "mscal/data/pixel_format.hpp"

extern char** environ;

namespace mscal::devices::ros2 {
namespace {

std::atomic<std::size_t> g_started{0};

constexpr std::size_t kHeader = 24;                    // "<4sIqQ" of the helper: a message, the number lost, or how it listens
constexpr std::uint64_t kMaxMessage = 256ull << 20;    // anything larger is not a camera frame

// Reads the fields of a serialised message (CDR, plain encoding; alignment counts from after the 4-byte header).
class Cdr {
 public:
  Cdr(const std::uint8_t* d, std::size_t n) : d_(d), n_(n) {
    if (n < 4 || d[0] != 0 || d[1] > 1) {
      ok_ = false;
      return;
    }
    swap_ = (d[1] == 1) != (std::endian::native == std::endian::little);
    d_ += 4, n_ -= 4;
  }
  template <typename T>
  T get() {
    at_ = (at_ + sizeof(T) - 1) / sizeof(T) * sizeof(T);
    T v{};
    if (!has(sizeof(T))) return v;
    std::uint8_t b[sizeof(T)];
    std::memcpy(b, d_ + at_, sizeof(T));
    if (swap_) std::reverse(b, b + sizeof(T));
    std::memcpy(&v, b, sizeof(T));
    at_ += sizeof(T);
    return v;
  }
  std::string text() {
    const auto n = get<std::uint32_t>();
    if (!has(n)) return {};
    std::string s(reinterpret_cast<const char*>(d_ + at_), n);
    at_ += n;
    while (!s.empty() && s.back() == '\0') s.pop_back();
    return s;
  }
  const std::uint8_t* bytes(std::size_t n) {
    if (!has(n)) return nullptr;
    const auto* p = d_ + at_;
    at_ += n;
    return p;
  }
  bool ok() const { return ok_; }

 private:
  bool has(std::size_t n) {
    if (!ok_ || at_ > n_ || n > n_ - at_) ok_ = false;
    return ok_;
  }
  const std::uint8_t* d_;
  std::size_t n_, at_ = 0;
  bool ok_ = true, swap_ = false;
};

std::int64_t read_stamp(Cdr& c) {
  const auto s = c.get<std::int32_t>();
  const auto ns = c.get<std::uint32_t>();
  (void)c.text();  // frame_id
  return static_cast<std::int64_t>(s) * 1'000'000'000 + ns;
}

// Beside the executable's installation, else the source tree's (development).
std::string installed_helper() {
  std::error_code ec;
  const fs::path exe = fs::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    const fs::path p = exe.parent_path().parent_path() / "share" / "mscal" / "ros2" / "mscal_ros2_stream.py";
    if (fs::exists(p, ec)) return p.string();
  }
#ifdef MSCAL_ROS2_HELPER
  if (fs::exists(MSCAL_ROS2_HELPER, ec)) return MSCAL_ROS2_HELPER;
#endif
  return {};
}

// One helper process and the thread that reads its messages.
class Listener {
 public:
  Listener(std::string k, std::string t) : kind(std::move(k)), topic(std::move(t)) {}
  ~Listener() { end(); }
  Listener(const Listener&) = delete;
  Listener& operator=(const Listener&) = delete;

  const std::string kind, topic;

  // 1 reliable, 0 best effort, -1 not said.
  int reliable() const { return reliable_; }

  template <typename OnMessage, typename OnLost>
  Status begin(std::vector<std::string> argv, std::vector<std::string> env, OnMessage on_message, OnLost on_lost) {
    int out[2], err[2];
    if (pipe2(out, O_CLOEXEC) != 0) return make_error("device.ros2", "no pipe for the ROS listener");
    if (pipe2(err, O_CLOEXEC) != 0) {
      close(out[0]), close(out[1]);
      return make_error("device.ros2", "no pipe for the ROS listener");
    }
    argv.insert(argv.end(), {"--kind", kind, "--topic", topic});
    std::vector<char*> a, e;
    for (auto& s : argv) a.push_back(s.data());
    for (auto& s : env) e.push_back(s.data());
    a.push_back(nullptr), e.push_back(nullptr);
    posix_spawn_file_actions_t files;
    posix_spawnattr_t attr;
    posix_spawn_file_actions_init(&files);
    posix_spawnattr_init(&attr);
    posix_spawn_file_actions_addopen(&files, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_adddup2(&files, out[1], 1);
    posix_spawn_file_actions_adddup2(&files, err[1], 2);
    // Its own process group: ended as a whole, and Ctrl-C in a terminal reaches mscal only.
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP);
    posix_spawnattr_setpgroup(&attr, 0);
    const int rc = posix_spawnp(&pid_, a[0], &files, &attr, a.data(), e.data());
    posix_spawn_file_actions_destroy(&files);
    posix_spawnattr_destroy(&attr);
    close(out[1]), close(err[1]);
    if (rc != 0) {
      pid_ = -1;
      close(out[0]), close(err[0]);
      return make_error("device.ros2", std::string("cannot start the ROS listener: ") + std::strerror(rc));
    }
    ++g_started;
    out_ = out[0], err_ = err[0];
    reader_ = std::thread([this, on_message, on_lost] { read_all(on_message, on_lost); });
    return ok_status();
  }

  // Ends the process (its own child only) and the reading.
  void end() {
    quit_ = true;
    if (pid_ > 0) {
      kill(-pid_, SIGTERM);
      for (int i = 0; i < 100 && pid_ > 0; ++i) {
        if (waitpid(pid_, nullptr, WNOHANG) != 0) pid_ = -1;
        else std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (pid_ > 0) {
        kill(-pid_, SIGKILL);
        waitpid(pid_, nullptr, 0);
        pid_ = -1;
      }
    }
    if (reader_.joinable()) reader_.join();
    if (out_ >= 0) close(out_), out_ = -1;
    if (err_ >= 0) close(err_), err_ = -1;
  }

  bool ended() const { return ended_; }
  std::string said() const {  // the last line of stderr
    std::lock_guard<std::mutex> lock(mu_);
    std::string s = text_;
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
    const auto nl = s.rfind('\n');
    return nl == std::string::npos ? s : s.substr(nl + 1);
  }

 private:
  // Waits for stdout; keeps what arrives on stderr meanwhile. False at the end of the stream or on end().
  bool wait_readable() {
    while (!quit_) {
      pollfd p[2] = {{out_, POLLIN, 0}, {err_open_ ? err_ : -1, POLLIN, 0}};
      if (poll(p, 2, 100) < 0 && errno != EINTR) return false;
      if (p[1].revents) {
        char b[4096];
        const auto n = ::read(err_, b, sizeof b);
        if (n <= 0) err_open_ = false;
        else {
          std::lock_guard<std::mutex> lock(mu_);
          text_.append(b, static_cast<std::size_t>(n));
          if (text_.size() > 16384) text_.erase(0, text_.size() - 8192);
        }
      }
      if (p[0].revents) return true;
    }
    return false;
  }
  bool read_exact(std::uint8_t* to, std::size_t n) {
    while (n > 0) {
      if (!wait_readable()) return false;
      const auto got = ::read(out_, to, n);
      if (got < 0 && errno == EINTR) continue;
      if (got <= 0) return false;
      to += got, n -= static_cast<std::size_t>(got);
    }
    return true;
  }
  template <typename OnMessage, typename OnLost>
  void read_all(const OnMessage& on_message, const OnLost& on_lost) {
    std::uint8_t h[kHeader];
    std::vector<std::uint8_t> body;
    while (read_exact(h, kHeader)) {
      std::uint32_t version = 0;
      std::int64_t received = 0;
      std::uint64_t size = 0;
      std::memcpy(&version, h + 4, 4);
      std::memcpy(&received, h + 8, 8);
      std::memcpy(&size, h + 16, 8);
      if (std::memcmp(h, "LOST", 4) == 0 && version == 1 && size == 0 && received >= 0) {
        on_lost(static_cast<std::size_t>(received));
        continue;
      }
      if (std::memcmp(h, "RELY", 4) == 0 && version == 1 && size == 0 && (received == 0 || received == 1)) {
        reliable_ = static_cast<int>(received);
        continue;
      }
      if (std::memcmp(h, "MSR2", 4) != 0 || version != 1 || size > kMaxMessage) break;
      body.resize(size);
      if (!read_exact(body.data(), size)) break;
      on_message(received, body);
    }
    // What it still had to say (why it ended).
    while (!quit_ && err_open_) {
      pollfd p{err_, POLLIN, 0};
      if (poll(&p, 1, 200) <= 0) break;
      char b[4096];
      const auto n = ::read(err_, b, sizeof b);
      if (n <= 0) break;
      std::lock_guard<std::mutex> lock(mu_);
      text_.append(b, static_cast<std::size_t>(n));
    }
    ended_ = true;
  }

  pid_t pid_ = -1;
  int out_ = -1, err_ = -1;
  bool err_open_ = true;
  std::atomic<bool> quit_{false}, ended_{false};
  std::atomic<int> reliable_{-1};
  std::thread reader_;
  mutable std::mutex mu_;
  std::string text_;
};

class Ros2Device final : public Device {
 public:
  Ros2Device(Options o, HardwarePolicy policy) : opt_(std::move(o)), policy_(std::move(policy)) {}
  ~Ros2Device() override { stop(); }

  DeviceIdentity identity() const override { return {"ros2", "", "ROS 2 topics", "", "", "ros2"}; }

  std::vector<StreamDesc> streams() const override {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<StreamDesc> out;
    if (!opt_.camera_topic.empty()) {
      StreamDesc d{"cam0", "images", 0, "unknown"};
      d.pixel_format = encoding_, d.source_pixel_format = encoding_;
      out.push_back(d);
    }
    if (!opt_.imu_topic.empty()) out.push_back({"imu0", "imu", 0, "unknown"});
    return out;
  }

  Status open() override {
    if (!policy_.hardware_enabled) return make_error("device.gate.hardware", "hardware is disabled (" + policy_.source + ")");
    if (!listeners_.empty()) return ok_status();
    std::vector<std::string> env;
    bool has_domain = false, has_localhost = false, has_ros = false;
    for (char** e = environ; e && *e; ++e) {
      const std::string s(*e);
      if (s.rfind("ROS_DOMAIN_ID=", 0) == 0) has_domain = true, domain_ = s.substr(14);
      if (s.rfind("ROS_LOCALHOST_ONLY=", 0) == 0) has_localhost = true;
      if (s.rfind("ROS_DISTRO=", 0) == 0) has_ros = true;
      env.push_back(s);
    }
    if (!has_domain) domain_ = std::to_string(opt_.domain_id), env.push_back("ROS_DOMAIN_ID=" + domain_);
    if (!has_localhost) env.push_back(std::string("ROS_LOCALHOST_ONLY=") + (opt_.localhost_only ? "1" : "0"));
    std::vector<std::string> command = opt_.helper;
    if (command.empty()) {
      const std::string script = installed_helper();
      if (script.empty()) return make_error("device.ros2", "the ROS listener script is not installed");
      // The system's python: ROS is built for it. exec: the process mscal ends is the listener itself.
      const std::string source = has_ros ? "" : "for s in /opt/ros/*/setup.bash; do . \"$s\"; done; ";
      command = {"/bin/bash", "-c", source + "exec /usr/bin/python3 \"$0\" \"$@\"", script};
    }
    if (!opt_.camera_topic.empty()) listeners_.push_back(std::make_unique<Listener>("images", opt_.camera_topic));
    if (!opt_.imu_topic.empty()) listeners_.push_back(std::make_unique<Listener>("imu", opt_.imu_topic));
    for (auto& l : listeners_) {
      const bool images = l->kind == "images";
      auto s = l->begin(command, env, [this, images](std::int64_t received, const std::vector<std::uint8_t>& m) {
        images ? on_image(received, m) : on_imu(received, m);
      }, [this, images](std::size_t total) { on_lost(images ? 0 : 1, total); });
      if (!s.ok()) return close_with(s.error());
    }
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(opt_.open_timeout_s);
    std::unique_lock<std::mutex> lock(mu_);
    for (;;) {
      if (!error_.empty()) {
        const Error e = make_error("device.ros2", error_);
        lock.unlock();
        return close_with(e);
      }
      const Listener* missing = nullptr;
      for (const auto& l : listeners_) {
        if (!(l->kind == "images" ? image_seen_ : imu_seen_)) missing = missing ? missing : l.get();
      }
      if (!missing) return ok_status();
      if (missing->ended() || std::chrono::steady_clock::now() > end) {
        const std::string said = missing->said();
        const Error e = make_error("device.ros2", "Nothing arrives on " + missing->topic + " (ROS domain " + domain_ + ")" +
                                                      (said.empty() ? "." : ": " + said + ".") + " Is the sensor's driver running?");
        lock.unlock();
        return close_with(e);
      }
      cv_.wait_for(lock, std::chrono::milliseconds(50));
    }
  }

  Status start(StreamSink& sink) override {
    if (listeners_.empty()) return make_error("device.ros2", "not open");
    std::lock_guard<std::mutex> lock(sink_mu_);
    sink_ = &sink;
    for (std::size_t k = 0; k < 2; ++k) {  // what was lost before the start does not count
      lost_before_[k] = lost_[k].value_or(0);
      if (lost_[k]) sink_->lost(kStreams[k], 0);
    }
    return ok_status();
  }

  void stop() override {
    {
      std::lock_guard<std::mutex> lock(sink_mu_);
      sink_ = nullptr;
    }
    listeners_.clear();
  }

  // Only when a listener ended by itself or its messages can no longer be read: nothing usable will come.
  bool wait_finished(double timeout_s) override {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    for (;;) {
      if (std::any_of(listeners_.begin(), listeners_.end(), [](const auto& l) { return l->ended(); })) return true;
      {
        std::lock_guard<std::mutex> lock(mu_);
        if (!error_.empty()) return true;
      }
      if (std::chrono::steady_clock::now() >= end) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  std::string ended_by_itself() const override {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!error_.empty()) return error_;
    }
    for (const auto& l : listeners_) {
      if (!l->ended()) continue;
      const std::string said = l->said();
      return "the listener on " + l->topic + " ended by itself" + (said.empty() ? "" : ": " + said);
    }
    return {};
  }

  Json settings_snapshot() const override {
    Json reliability = Json::object();
    for (const auto& l : listeners_) {
      const int r = l->reliable();
      reliability[l->kind == "images" ? "cam0" : "imu0"] = r < 0 ? Json(nullptr) : Json(r ? "reliable" : "best_effort");
    }
    return {{"read_only", true},
            {"reliability", reliability},
            {"camera_topic", opt_.camera_topic},
            {"imu_topic", opt_.imu_topic},
            {"ros_domain_id", domain_},
            {"host_time", "CLOCK_MONOTONIC when the message reached the listener"},
            {"device_time", "header.stamp; its clock is not stated by the driver"}};
  }

 private:
  static constexpr const char* kStreams[2] = {"cam0", "imu0"};
  void on_lost(std::size_t k, std::size_t total) {
    std::lock_guard<std::mutex> lock(sink_mu_);
    lost_[k] = total;
    if (sink_) sink_->lost(kStreams[k], total - std::min(total, lost_before_[k]));
  }
  Status close_with(const Error& e) {
    listeners_.clear();
    return e;
  }
  void on_image(std::int64_t received, const std::vector<std::uint8_t>& m) {
    // Before start() only the first one is read, for its format.
    std::unique_lock<std::mutex> sink_lock(sink_mu_);
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!sink_ && image_seen_) return;
    }
    auto s = parse_image(m.data(), m.size());
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!s.ok()) {
        if (error_.empty()) error_ = opt_.camera_topic + ": " + s.error().message;
        cv_.notify_all();
        return;
      }
      if (!image_seen_) encoding_ = s.value().encoding;
      image_seen_ = true;
    }
    cv_.notify_all();
    if (!sink_) return;
    s.value().stream = "cam0";
    s.value().stamp.host_ns = received;
    sink_->image(std::move(s).value());
  }
  void on_imu(std::int64_t received, const std::vector<std::uint8_t>& m) {
    auto s = parse_imu(m.data(), m.size());
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (!s.ok()) {
        if (error_.empty()) error_ = opt_.imu_topic + ": " + s.error().message;
        cv_.notify_all();
        return;
      }
      imu_seen_ = true;
    }
    cv_.notify_all();
    std::lock_guard<std::mutex> lock(sink_mu_);
    if (!sink_) return;
    s.value().stream = "imu0";
    s.value().stamp.host_ns = received;
    sink_->imu(std::move(s).value());
  }

  const Options opt_;
  const HardwarePolicy policy_;
  std::string domain_;
  std::vector<std::unique_ptr<Listener>> listeners_;
  mutable std::mutex mu_;  // the four below
  std::condition_variable cv_;
  std::string encoding_, error_;
  bool image_seen_ = false, imu_seen_ = false;
  std::mutex sink_mu_;  // held while a sample is delivered: none after stop()
  StreamSink* sink_ = nullptr;
  std::array<std::optional<std::size_t>, 2> lost_;  // as the listeners count; with sink_mu_, as the next
  std::array<std::size_t, 2> lost_before_{};
};

}  // namespace

std::size_t helpers_started() { return g_started; }

std::string to_selector(const Options& o) {
  return Json{{"camera_topic", o.camera_topic}, {"imu_topic", o.imu_topic}, {"domain_id", o.domain_id}, {"localhost_only", o.localhost_only}}.dump();
}

Result<Options> from_selector(const std::string& text) {
  try {
    const Json j = Json::parse(text);
    Options o;
    o.camera_topic = j.value("camera_topic", std::string());
    o.imu_topic = j.value("imu_topic", std::string());
    o.domain_id = j.value("domain_id", 0);
    o.localhost_only = j.value("localhost_only", true);
    return o;
  } catch (const std::exception& e) {
    return make_error("device.ros2", std::string("not a ROS topic selection: ") + e.what());
  }
}

Result<ImageSample> parse_image(const std::uint8_t* data, std::size_t size) {
  Cdr c(data, size);
  ImageSample s;
  s.stamp.device_ns = read_stamp(c);
  const auto height = c.get<std::uint32_t>(), width = c.get<std::uint32_t>();
  s.encoding = c.text();
  const bool big_endian = c.get<std::uint8_t>() != 0;
  const std::size_t step = c.get<std::uint32_t>();
  const std::size_t n = c.get<std::uint32_t>();
  const auto* px = c.bytes(n);
  if (!c.ok() || !px) return make_error("device.ros2", "not a sensor_msgs/Image message");
  const auto format = data::parse_pixel_format(s.encoding);
  if (!format) return make_error("device.ros2", "picture format '" + s.encoding + "' is not supported");
  if (width == 0 || height == 0 || width > 65535 || height > 65535) return make_error("device.ros2", "a picture without a size");
  const std::size_t row = std::size_t{width} * static_cast<std::size_t>(format->channels * format->bytes_per_value());
  if (step < row || n < step * (height - 1) + row) return make_error("device.ros2", "a picture with fewer pixels than its size");
  if (format->bytes_per_value() == 2 && big_endian != (std::endian::native == std::endian::big)) {
    return make_error("device.ros2", "pictures in the other byte order are not supported");
  }
  s.width = static_cast<int>(width), s.height = static_cast<int>(height);
  s.data.resize(row * height);
  if (step == row) std::memcpy(s.data.data(), px, s.data.size());
  else for (std::size_t y = 0; y < height; ++y) std::memcpy(s.data.data() + y * row, px + y * step, row);
  return s;
}

Result<ImuSample> parse_imu(const std::uint8_t* data, std::size_t size) {
  Cdr c(data, size);
  ImuSample s;
  s.stamp.device_ns = read_stamp(c);
  for (int i = 0; i < 4 + 9; ++i) (void)c.get<double>();  // orientation, its covariance
  for (auto& v : s.gyro) v = c.get<double>();
  for (int i = 0; i < 9; ++i) (void)c.get<double>();
  for (auto& v : s.accel) v = c.get<double>();
  for (int i = 0; i < 9; ++i) (void)c.get<double>();
  if (!c.ok()) return make_error("device.ros2", "not a sensor_msgs/Imu message");
  return s;
}

Result<std::unique_ptr<Device>> make_device(const Options& options, const HardwarePolicy& policy) {
  if (!policy.hardware_enabled) return make_error("device.gate.hardware", "hardware is disabled on this machine (" + policy.source + ")");
  if (options.camera_topic.empty() && options.imu_topic.empty()) return make_error("device.ros2", "no topic is chosen");
  return std::unique_ptr<Device>(std::make_unique<Ros2Device>(options, policy));
}

}  // namespace mscal::devices::ros2

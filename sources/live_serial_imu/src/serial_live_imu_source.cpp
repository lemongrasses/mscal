#include "mscal/sources/live_serial_imu/serial_live_imu_source.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include "mscal/core/error_codes.hpp"
#include "mscal/time/time_unit.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::sources::live_serial_imu {
namespace {

// ---------------------------------------------------------------------------
// Device selector parsing: "<path>[@<baud>]".
// ---------------------------------------------------------------------------

struct DeviceSpec {
  std::string path;
  int         baud{115200};
};

DeviceSpec parse_device_spec(const std::string& device) {
  DeviceSpec spec;
  const auto at = device.rfind('@');
  if (at != std::string::npos && at + 1 < device.size()) {
    const std::string suffix = device.substr(at + 1);
    const bool all_digits = !suffix.empty() &&
        std::all_of(suffix.begin(), suffix.end(),
                    [](unsigned char c) { return std::isdigit(c) != 0; });
    if (all_digits) {
      spec.path = device.substr(0, at);
      spec.baud = std::atoi(suffix.c_str());
      return spec;
    }
  }
  spec.path = device;
  return spec;
}

speed_t baud_to_speed(int baud, bool* ok) {
  *ok = true;
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
    default: break;
  }
  *ok = false;
  return B0;
}

// ---------------------------------------------------------------------------
// Wire-grammar line parsing -- intentionally the SAME column grammar as
// adapters/imu_csv (header aliases, column order); adapters/imu_csv itself
// is not modified. See serial_live_imu_source.hpp for the full rationale.
// ---------------------------------------------------------------------------

std::string trim(const std::string& s) {
  std::size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}

std::string to_lower(std::string s) {
  for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

std::vector<std::string> split_csv(const std::string& line) {
  std::vector<std::string> out;
  std::size_t start = 0;
  for (std::size_t i = 0; i <= line.size(); ++i) {
    if (i == line.size() || line[i] == ',') {
      out.push_back(trim(line.substr(start, i - start)));
      start = i + 1;
    }
  }
  return out;
}

bool parse_double(const std::string& s, double* out) {
  if (s.empty()) return false;
  const char* c   = s.c_str();
  char*       end = nullptr;
  errno = 0;
  *out = std::strtod(c, &end);
  if (end == c) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  return std::isfinite(*out);
}

enum class ColRole { Timestamp, Wx, Wy, Wz, Ax, Ay, Az, Unknown };

ColRole role_of(const std::string& name_lc) {
  if (name_lc == "t" || name_lc == "timestamp" || name_lc == "time" ||
      name_lc == "time_s" || name_lc == "timestamp_ns") return ColRole::Timestamp;
  if (name_lc == "wx" || name_lc == "gyro_x")  return ColRole::Wx;
  if (name_lc == "wy" || name_lc == "gyro_y")  return ColRole::Wy;
  if (name_lc == "wz" || name_lc == "gyro_z")  return ColRole::Wz;
  if (name_lc == "ax" || name_lc == "accel_x") return ColRole::Ax;
  if (name_lc == "ay" || name_lc == "accel_y") return ColRole::Ay;
  if (name_lc == "az" || name_lc == "accel_z") return ColRole::Az;
  return ColRole::Unknown;
}

struct HeaderLayout {
  int idx_t = -1, idx_wx = -1, idx_wy = -1, idx_wz = -1;
  int idx_ax = -1, idx_ay = -1, idx_az = -1;
  std::string timestamp_header_lc;
  bool valid() const {
    return idx_t >= 0 && idx_wx >= 0 && idx_wy >= 0 && idx_wz >= 0 &&
           idx_ax >= 0 && idx_ay >= 0 && idx_az >= 0;
  }
};

HeaderLayout resolve_header(const std::vector<std::string>& cols) {
  HeaderLayout h;
  for (std::size_t i = 0; i < cols.size(); ++i) {
    const std::string lc = to_lower(cols[i]);
    switch (role_of(lc)) {
      case ColRole::Timestamp:
        if (h.idx_t < 0) { h.idx_t = static_cast<int>(i); h.timestamp_header_lc = lc; }
        break;
      case ColRole::Wx: h.idx_wx = static_cast<int>(i); break;
      case ColRole::Wy: h.idx_wy = static_cast<int>(i); break;
      case ColRole::Wz: h.idx_wz = static_cast<int>(i); break;
      case ColRole::Ax: h.idx_ax = static_cast<int>(i); break;
      case ColRole::Ay: h.idx_ay = static_cast<int>(i); break;
      case ColRole::Az: h.idx_az = static_cast<int>(i); break;
      case ColRole::Unknown: break;
    }
  }
  return h;
}

// Time-unit resolution: an explicit header hint wins; otherwise the FIRST
// successfully parsed row's timestamp magnitude decides the unit for the
// whole capture run (cached, never re-inferred per line -- a streaming
// approximation of imu_csv's whole-file median heuristic, deliberately
// stable rather than re-guessing every row).
::mscal::TimeUnit infer_time_unit(double first_value,
                                  const std::string& header_lc) {
  using ::mscal::TimeUnit;
  if (header_lc == "timestamp_ns") return TimeUnit::Nanoseconds;
  if (header_lc == "time_s")       return TimeUnit::Seconds;
  const double m = std::fabs(first_value);
  if (m >= 1.0e17) return TimeUnit::Nanoseconds;
  if (m >= 1.0e14) return TimeUnit::Microseconds;
  if (m >= 1.0e11) return TimeUnit::Milliseconds;
  return TimeUnit::Seconds;
}

struct ParsedRow {
  bool ok{false};
  double t{0.0};
  double wx{0.0}, wy{0.0}, wz{0.0};
  double ax{0.0}, ay{0.0}, az{0.0};
};

ParsedRow parse_row(const std::vector<std::string>& cols, const HeaderLayout& h) {
  ParsedRow r;
  auto need = [&](int idx) {
    return idx >= 0 && static_cast<std::size_t>(idx) < cols.size();
  };
  if (!need(h.idx_t) || !need(h.idx_wx) || !need(h.idx_wy) || !need(h.idx_wz) ||
      !need(h.idx_ax) || !need(h.idx_ay) || !need(h.idx_az)) {
    return r;
  }
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_t)],  &r.t))  return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_wx)], &r.wx)) return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_wy)], &r.wy)) return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_wz)], &r.wz)) return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_ax)], &r.ax)) return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_ay)], &r.ay)) return r;
  if (!parse_double(cols[static_cast<std::size_t>(h.idx_az)], &r.az)) return r;
  r.ok = true;
  return r;
}

}  // namespace

struct SerialLiveImuSource::Impl {
  Impl()
      : queue{std::make_unique<lc::BoundedDeliveryQueue<lc::LiveImuSample>>(
            lc::LiveImuSourceConfig{}.recording_queue_capacity)},
        preview{std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>()},
        advisory{std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>()} {}

  lc::LiveImuSourceConfig config{};
  bool                    configured{false};

  mutable std::mutex              mutex;
  mutable std::condition_variable cv;
  lc::LiveSourceState state{lc::LiveSourceState::Unconfigured};
  std::string         last_error;
  bool                stop_requested{false};
  bool                production_done{false};

  std::uint64_t received{0};
  std::uint64_t rejected_invalid{0};

  lc::LiveTimestampSelector selector{};
  std::thread                thread;

  int  fd{-1};
  bool is_serial{false};

  std::unique_ptr<lc::BoundedDeliveryQueue<lc::LiveImuSample>> queue;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveImuSample>>      preview;
  std::unique_ptr<lc::LatestValueSlot<lc::LiveImuSample>>      advisory;

  void join_thread() {
    if (thread.joinable()) thread.join();
  }

  void close_fd() {
    if (fd >= 0) {
      ::close(fd);
      fd = -1;
    }
  }
};

SerialLiveImuSource::SerialLiveImuSource() : impl_{std::make_unique<Impl>()} {}

SerialLiveImuSource::~SerialLiveImuSource() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    im.stop_requested = true;
  }
  im.cv.notify_all();
  im.join_thread();
  im.close_fd();
}

::mscal::Status SerialLiveImuSource::configure(
    const lc::LiveImuSourceConfig& config) {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Unconfigured && im.state != S::Configured &&
        im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"serial_live_imu: configure() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (config.sensor_id.empty()) {
      return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                   "serial_live_imu: sensor_id is required");
    }
    if (config.device.empty()) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "serial_live_imu: device is required (a serial port path, e.g. "
          "\"/dev/ttyACM0\" or \"/dev/ttyACM0@115200\", or a fixture file "
          "path for tests)");
    }
  }
  im.join_thread();
  im.close_fd();

  std::lock_guard<std::mutex> lock(im.mutex);
  im.config     = config;
  im.configured = true;
  im.queue = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveImuSample>>(
      config.recording_queue_capacity);
  im.preview  = std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>();
  im.advisory = std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>();
  im.selector = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      config.sample_rate_hz > 0.0
          ? static_cast<std::int64_t>(1.0e9 / config.sample_rate_hz)
          : std::int64_t{1}}};
  im.stop_requested  = false;
  im.production_done = false;
  im.received          = 0;
  im.rejected_invalid  = 0;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

::mscal::Status SerialLiveImuSource::open() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Configured) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"serial_live_imu: open() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  im.state = S::Opening;

  const DeviceSpec spec = parse_device_spec(im.config.device);

  struct stat st{};
  if (::stat(spec.path.c_str(), &st) != 0) {
    im.state = S::Error;
    im.last_error = "serial_live_imu: failed to stat device: " + spec.path +
                    " (" + std::strerror(errno) + ")";
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 im.last_error);
  }
  const bool is_char_device = S_ISCHR(st.st_mode);
  const bool is_regular_file = S_ISREG(st.st_mode);
  if (!is_char_device && !is_regular_file) {
    im.state = S::Error;
    im.last_error =
        "serial_live_imu: device must be a serial character device or a "
        "regular fixture file: " + spec.path;
    return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                 im.last_error);
  }

  const int fd = ::open(spec.path.c_str(), O_RDONLY | O_NOCTTY);
  if (fd < 0) {
    im.state = S::Error;
    im.last_error = "serial_live_imu: failed to open device: " + spec.path +
                    " (" + std::strerror(errno) + ")";
    return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                 im.last_error);
  }

  if (is_char_device) {
    bool baud_ok = false;
    const speed_t speed = baud_to_speed(spec.baud, &baud_ok);
    if (!baud_ok) {
      ::close(fd);
      im.state = S::Error;
      im.last_error = "serial_live_imu: unsupported baud rate: " +
                      std::to_string(spec.baud);
      return ::mscal::Status::fail(::mscal::ErrorCode::InvalidArgument,
                                   im.last_error);
    }
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
      ::close(fd);
      im.state = S::Error;
      im.last_error = "serial_live_imu: tcgetattr failed: " + spec.path +
                      " (" + std::strerror(errno) + ")";
      return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                   im.last_error);
    }
    ::cfmakeraw(&tio);
    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);
    // VMIN=0, VTIME=5 (0.5 s): every read() attempt is bounded, so stop()
    // notices a stop request promptly even on an idle line -- see the
    // header comment's threading/shutdown note.
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 5;
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
      ::close(fd);
      im.state = S::Error;
      im.last_error = "serial_live_imu: tcsetattr failed: " + spec.path +
                      " (" + std::strerror(errno) + ")";
      return ::mscal::Status::fail(::mscal::ErrorCode::BackendUnavailable,
                                   im.last_error);
    }
    ::tcflush(fd, TCIFLUSH);
  }

  im.fd        = fd;
  im.is_serial = is_char_device;
  im.state     = S::Ready;
  return {};
}

::mscal::Status SerialLiveImuSource::start() {
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state != S::Ready) {
    return ::mscal::Status::fail(
        ::mscal::ErrorCode::InvalidArgument,
        std::string{"serial_live_imu: start() is illegal in state: "} +
            std::string{lc::live_source_state_name(im.state)});
  }
  im.state           = S::Capturing;
  im.stop_requested  = false;
  im.production_done = false;
  im.thread          = std::thread([this] { acquisition_loop(); });
  return {};
}

::mscal::Status SerialLiveImuSource::stop() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state == S::Capturing) im.state = S::Stopping;
    if (im.state == S::Stopping || im.state == S::Error || im.thread.joinable()) {
      im.stop_requested = true;
    }
  }
  im.cv.notify_all();
  im.join_thread();
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    if (im.state == lc::LiveSourceState::Stopping) {
      im.state = lc::LiveSourceState::Stopped;
    }
  }
  return {};
}

::mscal::Status SerialLiveImuSource::close() {
  stop();  // idempotent; joins the thread
  auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  using S = lc::LiveSourceState;
  if (im.state == S::Opening || im.state == S::Ready) {
    im.state = S::Stopped;
  }
  im.close_fd();
  if (im.queue) im.queue->close();
  return {};
}

::mscal::Status SerialLiveImuSource::reset() {
  auto& im = *impl_;
  {
    std::lock_guard<std::mutex> lock(im.mutex);
    using S = lc::LiveSourceState;
    if (im.state != S::Error && im.state != S::Stopped) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          std::string{"serial_live_imu: reset() is illegal in state: "} +
              std::string{lc::live_source_state_name(im.state)});
    }
    if (!im.configured) {
      return ::mscal::Status::fail(
          ::mscal::ErrorCode::InvalidArgument,
          "serial_live_imu: reset() requires a retained configuration");
    }
  }
  im.join_thread();
  im.close_fd();

  std::lock_guard<std::mutex> lock(im.mutex);
  im.queue = std::make_unique<lc::BoundedDeliveryQueue<lc::LiveImuSample>>(
      im.config.recording_queue_capacity);
  im.preview  = std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>();
  im.advisory = std::make_unique<lc::LatestValueSlot<lc::LiveImuSample>>();
  im.selector = lc::LiveTimestampSelector{lc::LiveTimestampSelectorOptions{
      im.config.sample_rate_hz > 0.0
          ? static_cast<std::int64_t>(1.0e9 / im.config.sample_rate_hz)
          : std::int64_t{1}}};
  im.stop_requested   = false;
  im.production_done  = false;
  im.received          = 0;
  im.rejected_invalid  = 0;
  im.last_error.clear();
  im.state = lc::LiveSourceState::Configured;
  return {};
}

lc::LiveSourceState SerialLiveImuSource::state() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.state;
}

lc::LiveImuCapabilities SerialLiveImuSource::capabilities() const {
  // Honest, static capability report: the wire grammar structurally carries
  // a timestamp column (has_device_timestamps = true), but no real firmware
  // was validated against it (no IMU hardware was available for this wave).
  // No discovery, no rate negotiation (sample_rate_hz is informational
  // only), no reconnect, no per-sample recording metadata beyond the
  // envelope itself.
  lc::LiveImuCapabilities caps;
  caps.has_device_timestamps = true;
  return caps;
}

lc::LiveSourceInfo SerialLiveImuSource::info() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  lc::LiveSourceInfo out;
  out.backend_name       = "serial_live_imu";
  out.source_id           = im.config.sensor_id;
  out.device_description  = im.config.device;
  out.device_clock_domain = lc::LiveClockDomain::DeviceEpochUnknown;
  return out;
}

lc::LiveSourceStats SerialLiveImuSource::stats() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  lc::LiveSourceStats out;
  out.received_from_backend       = im.received;
  out.recording_rejected_invalid  = im.rejected_invalid;
  out.timestamp_repeated          = im.selector.repeated_count();
  out.timestamp_regressed         = im.selector.regressed_count();
  out.timestamp_repaired          = im.selector.repaired_count();
  out.timestamp_overflow          = im.selector.overflow_count();
  out.recording_accepted          = im.queue->pushed_count();
  out.recording_rejected_overflow = im.queue->overflow_rejected_count();
  out.recording_rejected_closed   = im.queue->closed_rejected_count();
  out.preview_published           = im.preview->published_count();
  out.preview_replaced            = im.preview->replaced_count();
  out.advisory_published          = im.advisory->published_count();
  out.advisory_replaced           = im.advisory->replaced_count();
  return out;
}

std::string SerialLiveImuSource::last_error() const {
  const auto& im = *impl_;
  std::lock_guard<std::mutex> lock(im.mutex);
  return im.last_error;
}

lc::BoundedDeliveryQueue<lc::LiveImuSample>&
SerialLiveImuSource::recording_queue() {
  return *impl_->queue;
}

lc::LatestValueSlot<lc::LiveImuSample>& SerialLiveImuSource::preview_slot() {
  return *impl_->preview;
}

lc::LatestValueSlot<lc::LiveImuSample>& SerialLiveImuSource::advisory_slot() {
  return *impl_->advisory;
}

bool SerialLiveImuSource::wait_for_production_end(
    std::chrono::milliseconds timeout) const {
  const auto& im = *impl_;
  std::unique_lock<std::mutex> lock(im.mutex);
  return im.cv.wait_for(lock, timeout, [&] { return im.production_done; });
}

void SerialLiveImuSource::acquisition_loop() {
  auto&         im  = *impl_;
  std::uint64_t seq = 0;

  std::string  line_buf;
  HeaderLayout layout;
  bool         header_parsed = false;
  std::optional<::mscal::TimeUnit> resolved_unit;
  char buf[512];

  auto finish_production = [&] {
    std::lock_guard<std::mutex> lock(im.mutex);
    im.production_done = true;
    im.cv.notify_all();
  };
  auto fail_and_stop = [&](const std::string& message) {
    std::lock_guard<std::mutex> lock(im.mutex);
    im.state           = lc::LiveSourceState::Error;
    im.last_error       = message;
    im.production_done = true;
    im.cv.notify_all();
  };

  auto process_line = [&](std::string raw_line) {
    while (!raw_line.empty() && raw_line.back() == '\r') raw_line.pop_back();
    const std::string trimmed = trim(raw_line);
    if (trimmed.empty() || trimmed.front() == '#') return true;

    const auto cols = split_csv(trimmed);
    if (!header_parsed) {
      layout = resolve_header(cols);
      if (!layout.valid()) {
        fail_and_stop(
            "serial_live_imu: header missing required columns (need "
            "timestamp, wx/wy/wz, ax/ay/az)");
        return false;
      }
      header_parsed = true;
      return true;
    }

    const ParsedRow row = parse_row(cols, layout);
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      if (!row.ok) {
        ++im.rejected_invalid;
        return true;
      }
    }

    if (!resolved_unit) {
      resolved_unit = infer_time_unit(row.t, layout.timestamp_header_lc);
    }
    const std::int64_t t_device_ns =
        ::mscal::Timestamp::from_value(row.t, *resolved_unit).nanoseconds();
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();

    lc::LiveImuSample sample;
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      ++im.received;

      sample.source_id           = im.config.sensor_id;
      sample.seq                  = seq;
      sample.gyro_x_rad_s         = row.wx;
      sample.gyro_y_rad_s         = row.wy;
      sample.gyro_z_rad_s         = row.wz;
      sample.accel_x_m_s2         = row.ax;
      sample.accel_y_m_s2         = row.ay;
      sample.accel_z_m_s2         = row.az;
      sample.t_device_ns          = t_device_ns;
      sample.t_host_recv_ns       = now_ns;
      sample.device_clock_domain  = lc::LiveClockDomain::DeviceEpochUnknown;

      const lc::LiveTimestampSelection sel =
          im.selector.select(std::nullopt, t_device_ns, now_ns);
      sample.selected_ns       = sel.selected_ns;
      sample.selected_source   = sel.source;
      sample.selected_repaired = sel.repaired;
      sample.timestamp_anomaly = sel.anomaly;
    }
    im.queue->try_push(sample);
    im.preview->publish(sample);
    im.advisory->publish(std::move(sample));
    im.cv.notify_all();
    ++seq;
    return true;
  };

  for (;;) {
    {
      std::lock_guard<std::mutex> lock(im.mutex);
      if (im.stop_requested) return;
    }

    const ssize_t n = ::read(im.fd, buf, sizeof(buf));
    if (n < 0) {
      // EAGAIN/EWOULDBLOCK/EINTR: a benign VTIME-bounded timeout with no
      // data (or a signal interruption) -- not a device failure. Loop back
      // to re-check stop_requested, exactly the bounded-poll behavior the
      // header comment documents.
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
      fail_and_stop(std::string{"serial_live_imu: read failed ("} +
                    std::strerror(errno) + ")");
      return;
    }
    if (n == 0) {
      if (im.is_serial) {
        // VMIN=0/VTIME>0 on a character device: a zero-byte return means
        // "timeout elapsed with no data", not end-of-stream. Keep polling.
        continue;
      }
      // Fixture-file path: a genuine EOF. Mirrors OpenCvLiveCameraSource's
      // finite-script completion -- production ends, but lifecycle state
      // stays Capturing until the caller calls stop().
      finish_production();
      return;
    }

    line_buf.append(buf, static_cast<std::size_t>(n));
    for (;;) {
      const auto pos = line_buf.find('\n');
      if (pos == std::string::npos) break;
      const std::string one_line = line_buf.substr(0, pos);
      line_buf.erase(0, pos + 1);
      if (!process_line(one_line)) return;  // fatal header/protocol error
    }
  }
}

}  // namespace mscal::sources::live_serial_imu

#include "stream_times.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <string_view>

#include "mscal/core/fs.hpp"
#include "mscal/core/hash.hpp"
#include "mscal/core/parse.hpp"

namespace mscal::data {
namespace detail {

double quantile(std::vector<double>& v, double q) {
  const auto at = v.begin() + static_cast<std::ptrdiff_t>(q * static_cast<double>(v.size()));
  std::nth_element(v.begin(), at, v.end());
  return *at;
}

std::optional<ByArrival> clock_fault(const std::vector<double>& host, const std::vector<double>& device, bool small_jumps) {
  const std::size_t n = device.size();
  if (n < 10) return ByArrival::TooFew;
  std::vector<double> dt;
  std::size_t same = 0, back = 0;
  for (std::size_t i = 1; i < n; ++i) {
    dt.push_back(device[i] - device[i - 1]);
    same += dt.back() == 0 ? 1 : 0;
    back += dt.back() < 0 ? 1 : 0;
  }
  if (2 * same > n) return ByArrival::StandsStill;
  if (back > 0) return ByArrival::GoesBack;
  if (same > 0) return ByArrival::RepeatsATime;
  const double host_span = host.back() - host.front();
  if (std::abs(device.back() - device.front() - host_span) > 0.5 + 0.01 * host_span) return ByArrival::OffPace;
  const double usual = quantile(dt, 0.5);
  // How late a sample came is known but for a constant. Where the host saw the pause too, samples were lost. Where it did
  // not, they were lost among samples that came late together, or the clock stepped: then the least late samples after
  // it differ from those before by the step. Long enough to outlast a queue that empties, short enough for the drift.
  constexpr double kAround = 10.0, kDrift = 0.002;
  const auto late = [&](std::size_t i) { return host[i] - device[i]; };
  std::vector<double> before(n), after(n);
  std::deque<std::size_t> least;  // candidates for the least late sample within kAround, the least late first
  const auto slide = [&](std::size_t i, std::vector<double>& out) {
    while (!least.empty() && late(least.back()) >= late(i)) least.pop_back();
    least.push_back(i);
    while (std::abs(device[least.front()] - device[i]) > kAround) least.pop_front();
    out[i] = late(least.front());
  };
  for (std::size_t i = 0; i < n; ++i) slide(i, before);
  least.clear();
  for (std::size_t i = n; i-- > 0;) slide(i, after);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double d = device[i + 1] - device[i], moved = before[i] - after[i + 1];
    const double lost = d - usual;
    if (lost > 0.5 * usual && late(i) - late(i + 1) > 0.5 * lost && moved > std::max(0.5 * lost, kDrift) &&
        moved < 1.5 * lost + kDrift) {
      return ByArrival::Jumps;  // moved by more: a queue that empties
    }
    if (!small_jumps) continue;
    // What is left of the interval beside whole samples, either way: the lateness changes by the same, and stays so.
    const double part = d - std::max(1.0, std::round(d / usual)) * usual, by = part > 0 ? 1 : -1;
    if (std::abs(part) > kDrift && by * (late(i) - late(i + 1)) > 0.5 * std::abs(part) &&
        by * moved > std::max(0.5 * std::abs(part), kDrift) && by * moved < 1.5 * std::abs(part) + kDrift) {
      return ByArrival::Jumps;
    }
  }
  return std::nullopt;
}

namespace {

// The line from the device's clock to the host's: how late the earliest samples come, over time. A sample can come late
// but not early, so the earliest of each few seconds say most about the clock, and the middle of the slopes between
// them does not follow a busy stretch. Compared with least squares over all samples, with and without outliers, on
// simulated clocks (docs/evidence/camera_imu_live.md).
struct Line {
  double slope = 0;      // of the lateness: the host's seconds per device second, less 1
  double slope_std = 0;  // from the spread of the earliest samples about the line
  double at_start = 0;   // lateness on the line at the first sample
};

Line earliest_line(const std::vector<double>& host, const std::vector<double>& device) {
  const double span = device.back() - device.front();
  const double window = std::max(std::min(5.0, span / 12), span / 400);
  std::vector<std::pair<double, double>> k;
  double end = -1;
  for (std::size_t i = 0; i < device.size(); ++i) {
    const double x = device[i] - device.front(), y = (host[i] - host.front()) - x;
    if (x >= end) {
      k.emplace_back(x, y);
      end = (std::floor(x / window) + 1) * window;
    } else if (y < k.back().second) {
      k.back() = {x, y};
    }
  }
  std::vector<double> v;
  for (std::size_t i = 0; i < k.size(); ++i) {
    for (std::size_t j = i + 3; j < k.size(); ++j) v.push_back((k[j].second - k[i].second) / (k[j].first - k[i].first));
  }
  Line l;
  if (!v.empty()) l.slope = quantile(v, 0.5);
  v.clear();
  double mx = 0, sxx = 0;
  for (const auto& [x, y] : k) v.push_back(y - l.slope * x), mx += x / static_cast<double>(k.size());
  l.at_start = quantile(v, 0.5);
  for (auto& r : v) r = std::abs(r - l.at_start);
  for (const auto& p : k) sxx += (p.first - mx) * (p.first - mx);
  if (sxx > 0) l.slope_std = 1.25 * 1.4826 * quantile(v, 0.5) / std::sqrt(sxx);
  return l;
}

// 90th percentile of how far the intervals are from the usual one.
double unevenness(const std::vector<double>& t) {
  std::vector<double> d;
  for (std::size_t i = 1; i < t.size(); ++i) d.push_back(t[i] - t[i - 1]);
  const double usual = quantile(d, 0.5);
  for (auto& v : d) v = std::abs(v - usual);
  return quantile(d, 0.9);
}

template <typename F>
void each_line(std::string_view text, const F& f) {
  while (!text.empty()) {
    const auto nl = text.find('\n');
    const std::string_view line = text.substr(0, nl);
    if (!line.empty() && line[0] != '#') f(line);
    if (nl == std::string_view::npos) break;
    text.remove_prefix(nl + 1);
  }
}

// Fills in how a stream is timed. `written`, `own`: of every sample; `without`: samples that have no stamp. `past_a_jump`: a jump
// is no fault, only said (returned).
bool time_by_stamps(const std::vector<std::int64_t>& written, const std::vector<std::int64_t>& own, std::size_t without, bool ros_stamps,
                    bool past_a_jump, StreamTimes& out) {
  StreamClock& c = out.clock;
  if (without > 0 || own.empty()) {
    time_by_arrival(c, own.empty() ? ByArrival::NoStamps : ByArrival::SomeWithout);
    return false;
  }
  std::vector<double> host, dev;
  for (std::size_t i = 0; i < own.size(); ++i) {
    host.push_back(static_cast<double>(written[i] - written.front()) * 1e-9);
    dev.push_back(static_cast<double>(own[i] - own.front()) * 1e-9);
  }
  std::vector<double> steps;
  for (std::size_t i = 1; i < dev.size(); ++i) steps.push_back(dev[i] - dev[i - 1]);
  bool jumps = false;
  const auto fault_of = [&](bool small_jumps) {
    auto f = clock_fault(host, dev, small_jumps);
    if (f != ByArrival::Jumps) return f;
    jumps = true;
    if (past_a_jump) f.reset();
    return f;
  };
  auto fault = fault_of(false);
  if (!fault && unevenness(dev) > std::max(unevenness(host), 0.1 * quantile(steps, 0.5))) fault = ByArrival::LessEven;
  if (!fault && !jumps) fault = fault_of(true);
  if (fault) {
    time_by_arrival(c, *fault, ros_stamps);
    return jumps;
  }
  const Line l = earliest_line(host, dev);
  c.timed_by = ros_stamps ? "ros_header" : "own";
  c.drift_ppm = (1 / (1 + l.slope) - 1) * 1e6;
  c.drift_std_ppm = l.slope_std * 1e6;
  c.device_ns = own.front();
  c.host_ns = written.front() + std::llround(l.at_start * 1e9);
  std::vector<double> late;
  for (std::size_t i = 0; i < own.size(); ++i) {
    const std::int64_t t = c.host_ns + std::llround((1 + l.slope) * static_cast<double>(own[i] - c.device_ns));
    out.times.emplace(written[i], t);
    late.push_back(static_cast<double>(written[i] - t) * 1e-6);
  }
  c.late_median_ms = quantile(late, 0.5);
  c.late_p99_ms = quantile(late, 0.99);
  return jumps;
}

}  // namespace

std::unordered_map<std::int64_t, std::optional<std::int64_t>> parse_device_stamps(std::string_view text) {
  std::unordered_map<std::int64_t, std::optional<std::int64_t>> out;
  each_line(text, [&](std::string_view line) {
    const auto a = line.find(','), b = a == std::string_view::npos ? a : line.find(',', a + 1);
    if (b == std::string_view::npos) return;
    if (const auto w = parse_int64(line.substr(0, a))) out.emplace(*w, parse_int64(line.substr(a + 1, b - a - 1)));
  });
  return out;
}

StreamTimes recorded_stream_times(const fs::path& root, const fs::path& stream_dir, bool ros_stamps) {
  StreamTimes out;
  StreamClock& c = out.clock;
  time_by_arrival(c, ByArrival::NoStamps);
  const auto text = read_file(stream_dir / "device_stamps.csv");
  if (!text.ok()) return out;
  c.reason.clear();
  c.file = (stream_dir / "device_stamps.csv").lexically_relative(root).generic_string();
  c.sha256 = sha256_hex(text.value());
  const auto device = parse_device_stamps(text.value());
  const auto data = read_file(stream_dir / "data.csv");
  std::vector<std::int64_t> written, own;
  std::size_t without = 0;
  if (data.ok()) {
    each_line(data.value(), [&](std::string_view line) {
      const auto w = parse_int64(line.substr(0, line.find(',')));
      if (!w) return;
      const auto it = device.find(*w);
      if (it == device.end() || !it->second) ++without;
      else written.push_back(*w), own.push_back(*it->second);
    });
  }
  time_by_stamps(written, own, without, ros_stamps, false, out);
  return out;
}

}  // namespace detail

void LiveStreamTimes::add(std::int64_t host_ns, const std::optional<std::int64_t>& device_ns) {
  if (!host_.empty() && host_ns <= host_.back()) return;
  host_.push_back(host_ns);
  device_.push_back(device_ns.value_or(0));
  without_ += device_ns ? 0 : 1;
}

const StreamTimes& LiveStreamTimes::count() {
  times_ = {};
  constexpr auto kLeast_ns = static_cast<std::int64_t>(kLeast_s * 1e9);
  if (without_ == host_.size()) {
    time_by_arrival(times_.clock, ByArrival::NoStamps);
    return times_;
  }
  if (host_.back() - host_.front() < kLeast_ns) {
    time_by_arrival(times_.clock, ByArrival::TooLittleYet);
    return times_;
  }
  const bool believed = jump_since_ && host_.back() - *jump_since_ >= kLeast_ns;
  const bool jumps = detail::time_by_stamps(host_, device_, without_, ros_, !believed, times_);
  if (jumps) jump_since_ = jump_since_.value_or(host_.back());
  // Any other fault counts at once. A step can lose the computer's pace at first and, as more is allowed with time, look like a jump
  // later: that one is believed then, so that the stream does not go back to stamps it has left.
  else if (!times_.clock.by_stamps()) jump_since_ = host_.back() - kLeast_ns;
  else jump_since_.reset();
  return times_;
}

std::int64_t StreamTimes::at(std::int64_t written_ns) const {
  const auto it = times.find(written_ns);
  return it == times.end() ? written_ns : it->second;
}

void StreamTimes::apply(std::vector<ImageFrame>& frames) const {
  for (auto& f : frames) f.timestamp_ns = at(f.timestamp_ns);
}

void StreamTimes::apply(ImuColumns& c) const {
  const auto col = std::find(c.axes.begin(), c.axes.end(), -1);
  if (times.empty() || c.count == 0 || col == c.axes.end()) return;
  auto& t = c.columns[static_cast<std::size_t>(col - c.axes.begin())];
  const auto absolute = [&](double s) { return at(c.origin_ns + std::llround(s * 1e9)); };
  const std::int64_t origin = at(c.origin_ns);
  const auto moved = [&](double s) { return static_cast<double>(absolute(s) - origin) * 1e-9; };
  for (auto& p : c.lost_between) p = {moved(p.first), moved(p.second)};
  for (auto& v : t) v = moved(v);
  c.origin_ns = origin;
  c.t_first_s = t.front(), c.t_last_s = t.back();
  c.dt_mean_s = c.count > 1 ? (t.back() - t.front()) / static_cast<double>(c.count - 1) : 0;
  c.dt_max_s = 0, c.gaps = 0, c.long_gaps = 0, c.non_increasing = 0;
  double worst = 0;
  for (std::size_t i = 1; i < t.size(); ++i) {
    const double d = t[i] - t[i - 1];
    c.non_increasing += d > 0 ? 0 : 1;
    c.gaps += d > 3 * c.dt_mean_s ? 1 : 0;
    c.long_gaps += d > kImuGapS ? 1 : 0;
    c.dt_max_s = std::max(c.dt_max_s, d);
    worst = std::max(worst, std::abs(d - c.dt_mean_s));
  }
  c.dt_max_dev_ratio = c.dt_mean_s > 0 ? worst / c.dt_mean_s : 0;
}

const std::vector<ArrivalReason>& arrival_reasons() {
  static const std::vector<ArrivalReason> all = {
      // No clock that failed: there is none, or it could not be told.
      {ByArrival::NoStamps, "it has no times of its own", "it has no times of its own", false},
      {ByArrival::SomeWithout, "some samples have no time of its own", "some samples have no time of its own", false},
      {ByArrival::TooLittleYet, "too little has come to tell", "too little has come to tell", false},
      {ByArrival::AsTheSettingAsks, "as the setting asks", "as the setting asks", false},
      {ByArrival::TooFew, "its clock has too few samples to tell", "its ROS stamp has too few samples to tell", false},
      // Stamps for every sample, and they cannot be used.
      {ByArrival::StandsStill, "its clock stands still", "its ROS stamp stands still", true},
      {ByArrival::GoesBack, "its clock goes back", "its ROS stamp goes back", true},
      {ByArrival::RepeatsATime, "its clock repeats a time", "its ROS stamp repeats a time", true},
      {ByArrival::OffPace, "its clock does not keep the computer's pace", "its ROS stamp does not keep the computer's pace", true},
      {ByArrival::Jumps, "its clock jumps", "its ROS stamp jumps", true},
      {ByArrival::LessEven, "its clock is less even than the arrival", "its ROS stamp is less even than the arrival", true},
  };
  return all;
}

void time_by_arrival(StreamClock& c, ByArrival why, bool ros_stamps) {
  c.timed_by = "arrival", c.reason.clear(), c.failed = false;
  for (const auto& r : arrival_reasons()) {
    if (r.why != why) continue;
    c.reason = ros_stamps ? r.ros : r.own, c.failed = r.failed;
    return;
  }
}

StreamClock recorded_clock(const nlohmann::json& diagnostics, const std::string& sensor) {
  StreamClock c;
  if (!diagnostics.is_object() || !diagnostics.contains("stream_times") || !diagnostics["stream_times"].is_array()) return c;
  const auto text = [](const nlohmann::json& e, const char* key) { return e.contains(key) && e[key].is_string() ? e[key].get<std::string>() : std::string(); };
  for (const auto& e : diagnostics["stream_times"]) {
    if (!e.is_object() || text(e, "sensor") != sensor) continue;
    if (const std::string by = text(e, "timed_by"); !by.empty()) c.timed_by = by;
    c.reason = text(e, "reason");
    for (const auto& r : arrival_reasons()) {
      if (c.timed_by == "arrival" && (c.reason == r.own || c.reason == r.ros)) c.failed = r.failed;
    }
    break;
  }
  return c;
}

nlohmann::json to_json(const StreamClock& c) {
  nlohmann::json j = {{"timed_by", c.timed_by}};
  if (!c.reason.empty()) j["reason"] = c.reason;
  if (!c.file.empty()) j["file"] = c.file, j["sha256"] = c.sha256;
  if (c.by_stamps()) {
    j["drift_ppm"] = c.drift_ppm, j["drift_std_ppm"] = c.drift_std_ppm;
    j["device_ns"] = c.device_ns, j["host_ns"] = c.host_ns;
    j["arrival_late_ms"] = {{"median", c.late_median_ms}, {"p99", c.late_p99_ms}};
  }
  return j;
}

std::string timed_by_text(const StreamClock& c) {
  if (c.timed_by == "recording") return {};
  const std::string by = c.timed_by == "own" ? "by its own clock" : c.timed_by == "ros_header" ? "by its ROS stamp" : "by arrival";
  return c.reason.empty() ? by : by + " (" + c.reason + ")";
}

std::string stream_times_note(const nlohmann::json& diagnostics) {
  std::string s;
  if (!diagnostics.is_object() || !diagnostics.contains("stream_times")) return s;
  const auto& list = diagnostics["stream_times"];
  if (!list.is_array()) return s;
  for (const auto& e : list) {
    StreamClock c;
    c.timed_by = e.value("timed_by", c.timed_by), c.reason = e.value("reason", c.reason);
    if (const std::string how = timed_by_text(c); !how.empty()) s += (s.empty() ? "" : ", ") + e.value("sensor", std::string("stream")) + " " + how;
  }
  return s.empty() ? s : "Timed: " + s;
}

}  // namespace mscal::data

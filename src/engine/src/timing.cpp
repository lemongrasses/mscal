// Time quality of a dataset (timing.hpp).

#include "mscal/engine/timing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "mscal/algorithms/algorithm.hpp"
#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {
namespace {

std::string fmt(const char* f, double a, double b = 0, double c = 0) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}

StreamTiming frame_timing(const std::string& name, const std::string& kind, const std::vector<std::int64_t>& t) {
  StreamTiming s;
  s.stream = name;
  s.kind = kind;
  s.count = t.size();
  s.stamped = !t.empty() && std::none_of(t.begin(), t.end(), [](std::int64_t v) { return v == 0; });
  if (!s.stamped) return s;
  s.first_ns = *std::min_element(t.begin(), t.end());
  s.last_ns = *std::max_element(t.begin(), t.end());
  if (t.size() < 2) return s;
  s.duration_s = static_cast<double>(s.last_ns - s.first_ns) * 1e-9;
  const double mean = s.duration_s / static_cast<double>(t.size() - 1);
  s.rate_hz = mean > 0 ? 1.0 / mean : 0;
  for (std::size_t i = 1; i < t.size(); ++i) {
    const double dt = static_cast<double>(t[i] - t[i - 1]) * 1e-9;
    if (!(dt > 0)) ++s.non_increasing;
    if (dt > 3 * mean) ++s.gaps;
    s.largest_interval_s = std::max(s.largest_interval_s, dt);
    if (mean > 0) s.interval_jitter = std::max(s.interval_jitter, std::abs(dt - mean) / mean);
  }
  return s;
}

double check_threshold(Engine& engine, const char* algorithm, const char* check, double fallback) {
  if (auto algo = engine.registry().algorithm(algorithm)) {
    const auto* c = algorithms::find_check(algo->info(), check);
    if (c && c->default_threshold.is_number()) return c->default_threshold.get<double>();
  }
  return fallback;
}

}  // namespace

Result<TimingReport> dataset_timing(Engine& engine, const std::string& dataset_id) {
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  const fs::path root = engine.store().resolve_dataset_path(d.value());
  auto reader = data::open_reader(d.value().reader, root);
  if (!reader.ok()) return reader.error();
  TimingReport rep;
  rep.dataset_id = d.value().id;
  rep.dataset_name = d.value().name;
  rep.time_base = reader.value()->time_base();
  for (const auto& si : reader.value()->streams()) {
    if (si.kind == "images") {
      auto f = reader.value()->image_frames(si.name);
      if (!f.ok()) continue;
      std::vector<std::int64_t> t;
      for (const auto& x : f.value()) t.push_back(x.timestamp_ns);
      rep.streams.push_back(frame_timing(si.name, si.kind, t));
    } else if (si.kind == "lidar") {
      auto f = reader.value()->cloud_frames(si.name);
      if (!f.ok()) continue;
      std::vector<std::int64_t> t;
      for (const auto& x : f.value()) t.push_back(x.timestamp_ns);
      rep.streams.push_back(frame_timing(si.name, si.kind, t));
    } else if (si.kind == "imu") {
      auto c = reader.value()->read_imu(si.name, {});
      if (!c.ok()) continue;
      StreamTiming s;
      s.stream = si.name;
      s.kind = si.kind;
      s.count = c.value().count;
      s.stamped = s.count > 0;
      s.first_ns = c.value().origin_ns + static_cast<std::int64_t>(std::llround(c.value().t_first_s * 1e9));
      s.last_ns = c.value().origin_ns + static_cast<std::int64_t>(std::llround(c.value().t_last_s * 1e9));
      s.duration_s = c.value().t_last_s - c.value().t_first_s;
      s.rate_hz = c.value().dt_mean_s > 0 ? 1.0 / c.value().dt_mean_s : 0;
      s.interval_jitter = c.value().dt_max_dev_ratio;
      s.largest_interval_s = c.value().dt_max_s;
      s.non_increasing = c.value().non_increasing;
      s.gaps = c.value().gaps;
      rep.streams.push_back(s);
    }
  }
  // A converted rosbag2 recording: the converter's stamp report (scripts/convert/rosbag2_camera_imu.py 1.1).
  if (fs::exists(root / "sequence.json")) {
    auto text = read_file(root / "sequence.json");
    const model::Json seq = text.ok() ? model::Json::parse(text.value(), nullptr, false) : model::Json();
    if (seq.is_object() && seq.value("converter", "").rfind("rosbag2", 0) == 0) {
      rep.converter = {{"converter", seq["converter"]}, {"warnings", seq.value("warnings", model::Json::array())},
                       {"streams", model::Json::object()}};
      const model::Json streams = seq.value("streams", model::Json::object());
      for (const auto& [name, s] : streams.items()) {
        if (s.contains("stamps")) rep.converter["streams"][name] = s["stamps"];
      }
    }
  }

  // Findings.
  const double jitter_limit = check_threshold(engine, "imu_noise.allan", "rate_jitter", 0.2);
  for (const auto& s : rep.streams) {
    if (!s.stamped) {
      rep.findings.push_back(s.stream + ": no timestamps (time-based calibrations cannot use this stream)");
      continue;
    }
    if (s.non_increasing) {
      rep.findings.push_back(s.stream + ": " + std::to_string(s.non_increasing) +
                             " timestamps do not increase (a stepped or reset clock, or repeated samples)");
    }
    if (s.gaps) {
      rep.findings.push_back(s.stream + ": " + std::to_string(s.gaps) + " gaps over 3 sample intervals" +
                             fmt(" (largest %.1f ms)", s.largest_interval_s * 1e3));
    }
    if (s.kind == "imu" && s.interval_jitter > jitter_limit) {
      rep.findings.push_back(s.stream + fmt(": sample interval jitter %.3f (IMU noise needs <= %.2f: the IMU's own sample "
                                            "times, not receive times)", s.interval_jitter, jitter_limit));
    }
  }
  for (const auto& a : rep.streams) {
    if (a.kind != "images" || !a.stamped) continue;
    for (const auto& b : rep.streams) {
      if (b.kind != "imu" || !b.stamped) continue;
      const double overlap = static_cast<double>(std::min(a.last_ns, b.last_ns) - std::max(a.first_ns, b.first_ns)) * 1e-9;
      if (overlap <= 0) {
        rep.findings.push_back(a.stream + " and " + b.stream + ": no common time range (different clocks or not recorded "
                                                               "together); camera-IMU cannot use them as they are");
      }
    }
  }
  if (rep.converter.is_object()) {
    for (const auto& w : rep.converter["warnings"]) rep.findings.push_back("converter: " + w.get<std::string>());
    const auto& st = rep.converter["streams"];
    for (const auto& a : rep.streams) {
      if (a.kind != "images" || !st.contains(a.stream)) continue;
      for (const auto& b : rep.streams) {
        if (b.kind != "imu" || !st.contains(b.stream)) continue;
        const double ms = st[a.stream]["stamp_minus_receive_ms"].value("median", 0.0) -
                          st[b.stream]["stamp_minus_receive_ms"].value("median", 0.0);
        if (std::abs(ms) > 1000) {
          rep.findings.push_back(a.stream + " vs " + b.stream +
                                 fmt(": the stamps differ by about %.0f ms, beyond the 1 s range of the time-shift estimation; "
                                     "the clocks must be brought together by the sensor system (mscal does not change them)", ms));
        } else if (std::abs(ms) >= 50) {  // as the converter warns: near the default +-100 ms window
          rep.findings.push_back(a.stream + " vs " + b.stream +
                                 fmt(": the stamps differ by about %.0f ms (rough): set the camera-IMU task's max_shift_s to at "
                                     "least %.2f s (default 0.1, at most 1)", ms, std::min(1.0, std::ceil(std::abs(ms) * 1.5 / 10) / 100)));
        }
      }
    }
  }
  const std::string domain = rep.time_base.is_object() ? rep.time_base.value("clock_domain", "unknown") : "unknown";
  if (rep.streams.size() > 1 && (domain == "unknown" || domain.empty())) {
    rep.findings.push_back("clock domain unknown: mscal does not assume the streams share a clock; camera-IMU and LiDAR-IMU "
                           "estimate a constant offset (max_shift_s) and check it between the halves");
  }
  return rep;
}

model::Json to_json(const TimingReport& r) {
  model::Json streams = model::Json::array();
  for (const auto& s : r.streams) {
    streams.push_back({{"stream", s.stream}, {"kind", s.kind}, {"count", s.count}, {"stamped", s.stamped},
                       {"first_ns", s.first_ns}, {"last_ns", s.last_ns}, {"duration_s", s.duration_s}, {"rate_hz", s.rate_hz},
                       {"interval_jitter", s.interval_jitter}, {"largest_interval_s", s.largest_interval_s},
                       {"non_increasing", s.non_increasing}, {"gaps", s.gaps}});
  }
  return {{"dataset_id", r.dataset_id}, {"dataset", r.dataset_name}, {"streams", streams}, {"time_base", r.time_base},
          {"converter", r.converter}, {"findings", r.findings}};
}

}  // namespace mscal::engine

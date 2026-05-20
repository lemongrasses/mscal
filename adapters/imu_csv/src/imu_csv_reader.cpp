// Implementation of the IMU CSV adapter.
//
// The parser is intentionally simple: a tiny CSV split, header alias
// resolution, and a single forward pass that builds samples and gathers
// dt statistics and gyro/accel norm statistics in flight. yaml-cpp is
// NOT used here; the diagnostics struct is YAML-serialized by yaml_io
// in core/src/io/yaml_io.cpp.

#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/geometry/vec.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::imu_csv {
namespace {

// ---------------------------------------------------------------------------
// String helpers.
// ---------------------------------------------------------------------------

std::string trim(std::string_view s) {
  std::size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return std::string{s.substr(b, e - b)};
}

std::string to_lower(std::string s) {
  for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

bool is_blank(const std::string& s) {
  for (char c : s) {
    if (!std::isspace(static_cast<unsigned char>(c))) return false;
  }
  return true;
}

std::vector<std::string> split_csv(std::string_view line) {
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

bool parse_double(const std::string& s, double& out) {
  // std::from_chars on double is not universally supported on older GCC.
  // Use strtod which is fine for our deterministic CSV input.
  if (s.empty()) return false;
  const char* c   = s.c_str();
  char*       end = nullptr;
  errno = 0;
  out = std::strtod(c, &end);
  if (end == c) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  return std::isfinite(out);
}

// ---------------------------------------------------------------------------
// Header alias resolution.
// ---------------------------------------------------------------------------

enum class ColRole { Timestamp, Wx, Wy, Wz, Ax, Ay, Az, Unknown };

ColRole role_of(const std::string& name_lc) {
  if (name_lc == "t" || name_lc == "timestamp" || name_lc == "time" ||
      name_lc == "time_s" || name_lc == "timestamp_ns") {
    return ColRole::Timestamp;
  }
  if (name_lc == "wx" || name_lc == "gyro_x") return ColRole::Wx;
  if (name_lc == "wy" || name_lc == "gyro_y") return ColRole::Wy;
  if (name_lc == "wz" || name_lc == "gyro_z") return ColRole::Wz;
  if (name_lc == "ax" || name_lc == "accel_x") return ColRole::Ax;
  if (name_lc == "ay" || name_lc == "accel_y") return ColRole::Ay;
  if (name_lc == "az" || name_lc == "accel_z") return ColRole::Az;
  return ColRole::Unknown;
}

struct HeaderLayout {
  // Index per role (-1 = not present).
  int idx_t = -1, idx_wx = -1, idx_wy = -1, idx_wz = -1;
  int idx_ax = -1, idx_ay = -1, idx_az = -1;
  // Original timestamp header label (lowercased) — used by inference.
  std::string timestamp_header_lc;
};

Expected<HeaderLayout> resolve_header(const std::vector<std::string>& cols,
                                      const std::string& path,
                                      int line_no) {
  HeaderLayout h;
  for (std::size_t i = 0; i < cols.size(); ++i) {
    const std::string lc = to_lower(cols[i]);
    const ColRole     r  = role_of(lc);
    switch (r) {
      case ColRole::Timestamp:
        if (h.idx_t >= 0) {
          return Status::fail(ErrorCode::ImuCsvHeaderInvalid,
              path + ":" + std::to_string(line_no) +
              ": duplicate timestamp column '" + cols[i] + "'");
        }
        h.idx_t = static_cast<int>(i);
        h.timestamp_header_lc = lc;
        break;
      case ColRole::Wx: h.idx_wx = static_cast<int>(i); break;
      case ColRole::Wy: h.idx_wy = static_cast<int>(i); break;
      case ColRole::Wz: h.idx_wz = static_cast<int>(i); break;
      case ColRole::Ax: h.idx_ax = static_cast<int>(i); break;
      case ColRole::Ay: h.idx_ay = static_cast<int>(i); break;
      case ColRole::Az: h.idx_az = static_cast<int>(i); break;
      case ColRole::Unknown:
        // Permitted: extra unknown columns are ignored after a warning.
        // Doing so keeps the parser tolerant of well-known optional
        // sidecar columns (e.g. "seq").
        break;
    }
  }

  auto missing = [&](int idx, const char* what) -> std::string {
    if (idx < 0) return what;
    return {};
  };
  std::vector<std::string> missing_cols;
  for (auto m : {missing(h.idx_t,  "timestamp"),
                 missing(h.idx_wx, "wx/gyro_x"),
                 missing(h.idx_wy, "wy/gyro_y"),
                 missing(h.idx_wz, "wz/gyro_z"),
                 missing(h.idx_ax, "ax/accel_x"),
                 missing(h.idx_ay, "ay/accel_y"),
                 missing(h.idx_az, "az/accel_z")}) {
    if (!m.empty()) missing_cols.push_back(m);
  }
  if (!missing_cols.empty()) {
    std::string msg = path + ":" + std::to_string(line_no) +
                      ": IMU CSV header missing required columns: ";
    for (std::size_t i = 0; i < missing_cols.size(); ++i) {
      if (i) msg += ", ";
      msg += missing_cols[i];
    }
    return Status::fail(ErrorCode::ImuCsvHeaderInvalid, msg);
  }
  return h;
}

// ---------------------------------------------------------------------------
// Time-unit inference.
//
// Rules (in order):
//   1. options.force_time_unit, if set.
//   2. header label override: "timestamp_ns" -> ns, "time_s" -> seconds.
//   3. magnitude heuristic on median of |raw timestamps|.
//        |t| >= 1e17  -> ns
//        |t| >= 1e14  -> us
//        |t| >= 1e11  -> ms
//        otherwise    -> s   (covers relative-from-zero datasets too)
// ---------------------------------------------------------------------------

TimeUnit infer_time_unit(const std::vector<double>& raw,
                         const std::string& header_lc,
                         const std::optional<TimeUnit>& forced) {
  if (forced) return *forced;
  if (header_lc == "timestamp_ns") return TimeUnit::Nanoseconds;
  if (header_lc == "time_s")       return TimeUnit::Seconds;
  if (raw.empty())                 return TimeUnit::Seconds;

  std::vector<double> abs_vals;
  abs_vals.reserve(raw.size());
  for (double v : raw) abs_vals.push_back(std::fabs(v));
  const std::size_t mid = abs_vals.size() / 2;
  std::nth_element(abs_vals.begin(),
                   abs_vals.begin() + static_cast<std::ptrdiff_t>(mid),
                   abs_vals.end());
  const double m = abs_vals[mid];

  if (m >= 1.0e17) return TimeUnit::Nanoseconds;
  if (m >= 1.0e14) return TimeUnit::Microseconds;
  if (m >= 1.0e11) return TimeUnit::Milliseconds;
  return TimeUnit::Seconds;
}

// ---------------------------------------------------------------------------
// Diagnostics math.
// ---------------------------------------------------------------------------

void update_norm_stats(const Vec3& v,
                       double& min_norm, double& max_norm,
                       double& sum, double& sum_sq, std::int64_t& n) {
  const double nv = v.norm();
  if (n == 0 || nv < min_norm) min_norm = nv;
  if (n == 0 || nv > max_norm) max_norm = nv;
  sum    += nv;
  sum_sq += nv * nv;
  ++n;
}

void finalize_norm_stats(std::int64_t n, double sum, double sum_sq,
                         double& mean, double& std_dev) {
  if (n <= 0) {
    mean = 0.0; std_dev = 0.0; return;
  }
  mean = sum / static_cast<double>(n);
  const double var = std::max(0.0, (sum_sq / static_cast<double>(n)) - mean * mean);
  std_dev = std::sqrt(var);
}

// ---------------------------------------------------------------------------
// Main parser body. Operates on a stream so file and string callers share it.
// ---------------------------------------------------------------------------

Expected<ImuCsvLoadResult> load_from_stream(std::istream&        in,
                                            const std::string&   path,
                                            const SensorId&      sensor_id,
                                            const ImuCsvOptions& opts) {
  ImuCsvLoadResult out;
  out.dataset.sensor_id      = sensor_id;
  out.diagnostics.input_path = path;
  out.diagnostics.sensor_id  = sensor_id;
  out.diagnostics.timestamp_monotonic = true;

  std::string line;
  int line_no = 0;
  HeaderLayout layout;
  bool header_parsed = false;

  // Two passes over the rows happen logically: first we read raw
  // timestamps (to choose a unit), then we re-scale and compute deltas.
  // To keep memory bounded, we read all rows into a small structure
  // first. For Phase 1 datasets (~minutes of IMU at ~200Hz this is fine).
  std::vector<double> raw_t;
  std::vector<Vec3>   gyro;
  std::vector<Vec3>   accel;
  std::vector<int>    src_line;

  while (std::getline(in, line)) {
    ++line_no;
    if (is_blank(line)) continue;
    // strip trailing CR (handles CRLF on whatever platform produced the file).
    while (!line.empty() && (line.back() == '\r')) line.pop_back();
    if (!line.empty() && line.front() == '#') continue;

    auto cols = split_csv(line);

    if (!header_parsed) {
      auto h = resolve_header(cols, path, line_no);
      if (!h.ok()) return h.error();
      layout = h.value();
      header_parsed = true;
      continue;
    }

    auto need_idx = [&](int idx) -> bool {
      return idx >= 0 && static_cast<std::size_t>(idx) < cols.size();
    };
    if (!need_idx(layout.idx_t) || !need_idx(layout.idx_wx) ||
        !need_idx(layout.idx_wy) || !need_idx(layout.idx_wz) ||
        !need_idx(layout.idx_ax) || !need_idx(layout.idx_ay) ||
        !need_idx(layout.idx_az)) {
      return Status::fail(ErrorCode::ImuCsvRowInvalid,
          path + ":" + std::to_string(line_no) +
          ": row has fewer columns than the header expected");
    }

    double t  = 0.0;
    double wx = 0.0, wy = 0.0, wz = 0.0;
    double ax = 0.0, ay = 0.0, az = 0.0;
    auto parse = [&](int idx, double& v, const char* what) -> Status {
      const std::size_t k = static_cast<std::size_t>(idx);
      if (!parse_double(cols[k], v)) {
        return Status::fail(ErrorCode::ImuCsvRowInvalid,
            path + ":" + std::to_string(line_no) +
            ": non-numeric value '" + cols[k] + "' in column '" + what + "'");
      }
      return {};
    };
    for (auto s : {parse(layout.idx_t, t, "timestamp"),
                   parse(layout.idx_wx, wx, "wx"),
                   parse(layout.idx_wy, wy, "wy"),
                   parse(layout.idx_wz, wz, "wz"),
                   parse(layout.idx_ax, ax, "ax"),
                   parse(layout.idx_ay, ay, "ay"),
                   parse(layout.idx_az, az, "az")}) {
      if (!s.ok()) return s;
    }

    raw_t.push_back(t);
    gyro.push_back(Vec3{wx, wy, wz});
    accel.push_back(Vec3{ax, ay, az});
    src_line.push_back(line_no);

    if (opts.max_rows > 0 &&
        static_cast<std::int64_t>(raw_t.size()) >= opts.max_rows) {
      break;
    }
  }

  if (!header_parsed) {
    return Status::fail(ErrorCode::ImuCsvHeaderInvalid,
        path + ": IMU CSV is empty (no header found)");
  }
  if (raw_t.empty()) {
    return Status::fail(ErrorCode::DatasetError,
        path + ": IMU CSV has a header but no data rows");
  }

  const TimeUnit unit = infer_time_unit(raw_t, layout.timestamp_header_lc,
                                        opts.force_time_unit);
  out.diagnostics.inferred_time_unit = unit;

  // Convert to canonical ns and copy into the dataset.
  out.dataset.samples.reserve(raw_t.size());
  for (std::size_t i = 0; i < raw_t.size(); ++i) {
    ImuSample s;
    s.t          = Timestamp::from_value(raw_t[i], unit);
    s.gyro_rad_s = gyro[i];
    s.accel_m_s2 = accel[i];
    out.dataset.samples.push_back(s);
  }

  // ---- Diagnostics: timing -------------------------------------------------
  const std::int64_t n = static_cast<std::int64_t>(out.dataset.samples.size());
  out.diagnostics.sample_count = n;

  // All timing arithmetic happens in int64 nanoseconds. The seconds()
  // conversion is only applied to small differences so we never lose
  // precision when timestamps come from a wide-epoch source (e.g. 13-digit
  // posix milliseconds).
  const std::int64_t first_ns = out.dataset.samples.front().t.nanoseconds();
  const std::int64_t last_ns  = out.dataset.samples.back().t.nanoseconds();
  out.diagnostics.duration_s =
      static_cast<double>(last_ns - first_ns) * 1.0e-9;

  std::vector<double> dts;
  dts.reserve(out.dataset.samples.size() > 0 ? out.dataset.samples.size() - 1 : 0);
  std::int64_t non_mono = 0;
  std::int64_t dups     = 0;
  double max_pos_dt     = 0.0;
  for (std::size_t i = 1; i < out.dataset.samples.size(); ++i) {
    const std::int64_t dt_ns = out.dataset.samples[i].t.nanoseconds() -
                               out.dataset.samples[i - 1].t.nanoseconds();
    const double dt = static_cast<double>(dt_ns) * 1.0e-9;
    if (dt_ns < 0) {
      ++non_mono;
      out.diagnostics.warnings.push_back(
          path + ":" + std::to_string(src_line[i]) +
          ": non-monotonic timestamp (dt=" + std::to_string(dt) + "s)");
    } else if (dt_ns == 0) {
      ++dups;
      out.diagnostics.warnings.push_back(
          path + ":" + std::to_string(src_line[i]) +
          ": duplicate timestamp");
    } else {
      dts.push_back(dt);
      if (dt > max_pos_dt) max_pos_dt = dt;
    }
  }
  out.diagnostics.non_monotonic_count       = non_mono;
  out.diagnostics.duplicate_timestamp_count = dups;
  out.diagnostics.timestamp_monotonic       = (non_mono == 0);
  out.diagnostics.max_gap_s                 = max_pos_dt;

  double median_dt = 0.0;
  if (!dts.empty()) {
    const std::size_t mid = dts.size() / 2;
    std::nth_element(dts.begin(),
                     dts.begin() + static_cast<std::ptrdiff_t>(mid),
                     dts.end());
    median_dt = dts[mid];
  }
  out.diagnostics.median_dt_s = median_dt;
  out.diagnostics.sample_rate_hz =
      (median_dt > 0.0) ? (1.0 / median_dt) : 0.0;

  const double gap_threshold = (median_dt > 0.0)
                                   ? opts.gap_threshold_factor * median_dt
                                   : 0.0;
  out.diagnostics.gap_threshold_s = gap_threshold;
  std::int64_t gap_count = 0;
  if (gap_threshold > 0.0) {
    for (double dt : dts) if (dt > gap_threshold) ++gap_count;
  }
  out.diagnostics.gap_count = gap_count;

  // ---- Diagnostics: norm statistics ----------------------------------------
  double g_min = 0.0, g_max = 0.0, g_sum = 0.0, g_sq = 0.0;
  double a_min = 0.0, a_max = 0.0, a_sum = 0.0, a_sq = 0.0;
  std::int64_t gn = 0, an = 0;
  for (const auto& s : out.dataset.samples) {
    update_norm_stats(s.gyro_rad_s,  g_min, g_max, g_sum, g_sq, gn);
    update_norm_stats(s.accel_m_s2,  a_min, a_max, a_sum, a_sq, an);
  }
  out.diagnostics.gyro_norm_min  = g_min;
  out.diagnostics.gyro_norm_max  = g_max;
  finalize_norm_stats(gn, g_sum, g_sq,
                      out.diagnostics.gyro_norm_mean,
                      out.diagnostics.gyro_norm_std);
  out.diagnostics.accel_norm_min = a_min;
  out.diagnostics.accel_norm_max = a_max;
  finalize_norm_stats(an, a_sum, a_sq,
                      out.diagnostics.accel_norm_mean,
                      out.diagnostics.accel_norm_std);

  // ---- ImuMetadata back-fill so the dataset is self-describing -------------
  out.dataset.metadata.source_path             = path;
  out.dataset.metadata.inferred_time_unit      = unit;
  out.dataset.metadata.inferred_sample_rate_hz = out.diagnostics.sample_rate_hz;
  out.dataset.metadata.row_count               = n;

  if (out.diagnostics.duration_s <= 0.0) {
    out.diagnostics.warnings.push_back(
        path + ": non-positive total duration (" +
        std::to_string(out.diagnostics.duration_s) + " s)");
  }

  return out;
}

}  // namespace

// ---------------------------------------------------------------------------

Expected<ImuCsvLoadResult> load_imu_csv(const std::string&  path,
                                        const SensorId&     sensor_id,
                                        const ImuCsvOptions& opts) {
  std::ifstream in{path};
  if (!in) {
    return Status::fail(ErrorCode::IoError,
                        "cannot open IMU CSV: " + path);
  }
  return load_from_stream(in, path, sensor_id, opts);
}

Expected<ImuCsvLoadResult> load_imu_csv_from_string(
    const std::string&  csv_text,
    const std::string&  diagnostic_path,
    const SensorId&     sensor_id,
    const ImuCsvOptions& opts) {
  std::istringstream in{csv_text};
  return load_from_stream(in, diagnostic_path, sensor_id, opts);
}

}  // namespace mscal::adapters::imu_csv

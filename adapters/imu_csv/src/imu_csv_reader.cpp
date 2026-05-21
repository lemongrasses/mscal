// Implementation of the IMU CSV adapter.
//
// The parser produces a canonical mscal::ImuDataset paired with the
// format-neutral ImuAdapterMetadata. Format-neutral diagnostics
// (sample_count, dt stats, norm stats, gap detection) are computed by
// adapters/common::build_imu_diagnostics() so every IMU adapter shares
// the same diagnostics pipeline.
//
// CSV-specific warnings — the line-numbered "non-monotonic timestamp"
// and "duplicate timestamp" notes — are emitted by this file and stored
// in metadata.warnings, then propagated into diagnostics.warnings by the
// builder. That keeps the line-number provenance attached to the
// concrete adapter while still letting the diagnostics builder be
// format-neutral.

#include "mscal/adapters/imu_csv/imu_csv_reader.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <istream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/adapters/common/imu_diagnostics_builder.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/geometry/vec.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::imu_csv {
namespace {

namespace common = ::mscal::adapters::common;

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
  for (auto& c : s) {
    c = static_cast<char>(
        std::tolower(static_cast<unsigned char>(c)));
  }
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
  int idx_t = -1, idx_wx = -1, idx_wy = -1, idx_wz = -1;
  int idx_ax = -1, idx_ay = -1, idx_az = -1;
  std::string timestamp_header_lc;
};

::mscal::Expected<HeaderLayout> resolve_header(
    const std::vector<std::string>& cols,
    const std::string& path,
    int line_no) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;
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
// ---------------------------------------------------------------------------

::mscal::TimeUnit infer_time_unit(
    const std::vector<double>& raw,
    const std::string& header_lc,
    const std::optional<::mscal::TimeUnit>& forced) {
  using ::mscal::TimeUnit;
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
// Main parser body. Produces canonical ImuDataset + ImuAdapterMetadata.
// Format-neutral diagnostics are computed downstream.
// ---------------------------------------------------------------------------

::mscal::Expected<common::ImuDatasetLoad> parse_csv_stream(
    std::istream&            in,
    const std::string&       path,
    const ::mscal::SensorId& sensor_id,
    const ImuCsvOptions&     opts) {
  using ::mscal::ErrorCode;
  using ::mscal::ImuSample;
  using ::mscal::Status;
  using ::mscal::Timestamp;
  using ::mscal::Vec3;

  common::ImuDatasetLoad out;
  out.dataset.sensor_id   = sensor_id;
  out.metadata.adapter_name    = "csv";
  out.metadata.detected_format = "csv";
  out.metadata.input_path      = path;

  std::string line;
  int line_no = 0;
  HeaderLayout layout;
  bool header_parsed = false;

  std::vector<double> raw_t;
  std::vector<Vec3>   gyro;
  std::vector<Vec3>   accel;
  std::vector<int>    src_line;

  while (std::getline(in, line)) {
    ++line_no;
    if (is_blank(line)) continue;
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

  const ::mscal::TimeUnit unit =
      infer_time_unit(raw_t, layout.timestamp_header_lc, opts.force_time_unit);
  out.metadata.timestamp_unit_inferred = common::time_unit_label(unit);

  out.dataset.samples.reserve(raw_t.size());
  for (std::size_t i = 0; i < raw_t.size(); ++i) {
    ImuSample s;
    s.t          = Timestamp::from_value(raw_t[i], unit);
    s.gyro_rad_s = gyro[i];
    s.accel_m_s2 = accel[i];
    out.dataset.samples.push_back(s);
  }

  // ImuMetadata back-fill so the dataset is self-describing without
  // having to inspect the adapter metadata.
  out.dataset.metadata.source_path         = path;
  out.dataset.metadata.inferred_time_unit  = unit;
  out.dataset.metadata.row_count           =
      static_cast<std::int64_t>(out.dataset.samples.size());

  // CSV-specific warnings: per-row line-numbered notes for duplicates and
  // non-monotonic timestamps. These are stored in metadata.warnings; the
  // format-neutral diagnostics builder will copy them into the
  // ImuDiagnostics.warnings field so consumers see them in one place.
  for (std::size_t i = 1; i < out.dataset.samples.size(); ++i) {
    const std::int64_t dt_ns =
        out.dataset.samples[i].t.nanoseconds() -
        out.dataset.samples[i - 1].t.nanoseconds();
    if (dt_ns < 0) {
      const double dt = static_cast<double>(dt_ns) * 1.0e-9;
      out.metadata.warnings.push_back(
          path + ":" + std::to_string(src_line[i]) +
          ": non-monotonic timestamp (dt=" + std::to_string(dt) + "s)");
    } else if (dt_ns == 0) {
      out.metadata.warnings.push_back(
          path + ":" + std::to_string(src_line[i]) +
          ": duplicate timestamp");
    }
  }

  return out;
}

// Compute the median dt so we can populate ImuMetadata.inferred_sample_rate_hz
// without re-running the full diagnostics builder. We need this because the
// legacy CSV API exposed inferred_sample_rate_hz, and tests check it.
double compute_median_dt_s(
    const std::vector<::mscal::ImuSample>& samples) {
  if (samples.size() < 2) return 0.0;
  std::vector<double> dts;
  dts.reserve(samples.size() - 1);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const std::int64_t dt_ns =
        samples[i].t.nanoseconds() - samples[i - 1].t.nanoseconds();
    if (dt_ns > 0) dts.push_back(static_cast<double>(dt_ns) * 1.0e-9);
  }
  if (dts.empty()) return 0.0;
  const std::size_t mid = dts.size() / 2;
  std::nth_element(dts.begin(),
                   dts.begin() + static_cast<std::ptrdiff_t>(mid),
                   dts.end());
  return dts[mid];
}

}  // namespace

// ---------------------------------------------------------------------------
// Public entry points.
// ---------------------------------------------------------------------------

::mscal::Expected<common::ImuDatasetLoad>
load_imu_csv_dataset_from_string(
    const std::string&       csv_text,
    const std::string&       diagnostic_path,
    const ::mscal::SensorId& sensor_id,
    const ImuCsvOptions&     opts) {
  std::istringstream in{csv_text};
  auto result = parse_csv_stream(in, diagnostic_path, sensor_id, opts);
  if (!result.ok()) return result.error();
  auto& load = result.value();
  const double median_dt = compute_median_dt_s(load.dataset.samples);
  load.dataset.metadata.inferred_sample_rate_hz =
      (median_dt > 0.0) ? (1.0 / median_dt) : 0.0;
  return load;
}

::mscal::Expected<ImuCsvLoadResult> load_imu_csv_from_string(
    const std::string&       csv_text,
    const std::string&       diagnostic_path,
    const ::mscal::SensorId& sensor_id,
    const ImuCsvOptions&     opts) {
  auto loaded =
      load_imu_csv_dataset_from_string(csv_text, diagnostic_path,
                                       sensor_id, opts);
  if (!loaded.ok()) return loaded.error();

  ImuCsvLoadResult out;
  out.dataset = std::move(loaded.value().dataset);
  out.diagnostics = common::build_imu_diagnostics(
      out.dataset, loaded.value().metadata, opts.gap_threshold_factor);
  return out;
}

::mscal::Expected<ImuCsvLoadResult> load_imu_csv(
    const std::string&       path,
    const ::mscal::SensorId& sensor_id,
    const ImuCsvOptions&     opts) {
  std::ifstream in{path};
  if (!in) {
    return ::mscal::Status::fail(::mscal::ErrorCode::IoError,
                                 "cannot open IMU CSV: " + path);
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return load_imu_csv_from_string(buf.str(), path, sensor_id, opts);
}

// ---------------------------------------------------------------------------
// ImuCsvReader (IImuDatasetReader implementation).
// ---------------------------------------------------------------------------

::mscal::Expected<common::ImuDatasetLoad> ImuCsvReader::read(
    const common::ImuDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::SensorId;
  using ::mscal::SensorKind;
  using ::mscal::Status;

  const SensorId sid{SensorKind::Imu, config.sensor_id};

  ImuCsvOptions opts = opts_;
  if (opts.gap_threshold_factor <= 0.0) {
    opts.gap_threshold_factor = config.gap_threshold_factor;
  }
  if (opts.max_rows == 0 && config.max_rows > 0) {
    opts.max_rows = config.max_rows;
  }
  if (!opts.force_time_unit && config.timestamp_unit_override) {
    opts.force_time_unit =
        common::parse_time_unit_label(*config.timestamp_unit_override);
  }

  std::ifstream in{config.input_path};
  if (!in) {
    return Status::fail(ErrorCode::IoError,
        "cannot open IMU CSV: " + config.input_path.string());
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return load_imu_csv_dataset_from_string(buf.str(),
                                          config.input_path.string(),
                                          sid, opts);
}

// ---------------------------------------------------------------------------
// Sniffer + registration.
// ---------------------------------------------------------------------------

bool sniff_imu_csv(const std::filesystem::path& path) noexcept {
  std::error_code ec;
  if (!std::filesystem::exists(path, ec)) return false;
  // Cheap path: extension hint. .csv files are always considered
  // plausibly CSV without opening them.
  std::string ext;
  for (char c : path.extension().string()) {
    ext.push_back(static_cast<char>(
        std::tolower(static_cast<unsigned char>(c))));
  }
  if (ext == ".csv" || ext == ".tsv" || ext == ".txt") return true;

  // Fallback: open and look for an IMU CSV-looking header in the first
  // non-comment, non-blank line. Adapter sniffers MUST NOT raise on a
  // bad open; treat any I/O failure as "not me".
  std::ifstream in{path};
  if (!in) return false;
  std::string line;
  int lines_scanned = 0;
  while (std::getline(in, line) && lines_scanned < 10) {
    ++lines_scanned;
    while (!line.empty() && (line.back() == '\r')) line.pop_back();
    if (line.empty()) continue;
    bool blank = true;
    for (char c : line) {
      if (!std::isspace(static_cast<unsigned char>(c))) { blank = false; break; }
    }
    if (blank) continue;
    if (!line.empty() && line.front() == '#') continue;
    // First real line — does it look like an IMU CSV header?
    if (line.find(',') == std::string::npos) return false;
    std::string lc;
    lc.reserve(line.size());
    for (char c : line) {
      lc.push_back(static_cast<char>(
          std::tolower(static_cast<unsigned char>(c))));
    }
    const bool has_time = lc.find("timestamp") != std::string::npos ||
                          lc.find("time")      != std::string::npos ||
                          lc.find(",t,")       != std::string::npos ||
                          lc.rfind("t,", 0) == 0;
    const bool has_axis = (lc.find("wx") != std::string::npos ||
                           lc.find("gyro_x") != std::string::npos) &&
                          (lc.find("ax") != std::string::npos ||
                           lc.find("accel_x") != std::string::npos);
    return has_time && has_axis;
  }
  return false;
}

void register_imu_csv_adapter(common::ImuAdapterRegistry& registry) {
  common::ImuAdapterRegistry::Entry e;
  e.name        = "csv";
  e.description = "IMU CSV (M1 columns: t,wx,wy,wz,ax,ay,az)";
  e.factory     = []() -> std::unique_ptr<common::IImuDatasetReader> {
    return std::make_unique<ImuCsvReader>();
  };
  e.sniff       = [](const std::filesystem::path& p) {
    return sniff_imu_csv(p);
  };
  registry.register_adapter(std::move(e));
}

}  // namespace mscal::adapters::imu_csv

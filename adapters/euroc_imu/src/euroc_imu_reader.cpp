#include "mscal/adapters/euroc_imu/euroc_imu_reader.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/geometry/vec.hpp"
#include "mscal/sensors/imu_sample.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/time_unit.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::euroc_imu {
namespace fs = std::filesystem;

namespace common = ::mscal::adapters::common;

namespace {

constexpr const char* kAdapterName = "euroc_imu";
constexpr const char* kFormatName  = "euroc_imu";

std::string trim(std::string_view s) {
  std::size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return std::string{s.substr(b, e - b)};
}

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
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

std::string normalize_header_cell(std::string cell) {
  cell = trim(cell);
  while (!cell.empty() && cell.front() == '#') {
    cell.erase(cell.begin());
    cell = trim(cell);
  }
  return to_lower(cell);
}

std::string strip_bracket_unit_suffix(std::string lc) {
  const auto bracket = lc.find('[');
  if (bracket != std::string::npos) {
    lc = trim(lc.substr(0, bracket));
  }
  return lc;
}

bool is_euroc_timestamp_header(const std::string& lc) {
  if (lc == "timestamp_ns" || lc == "timestamp") return true;
  if (lc.rfind("timestamp", 0) != 0) return false;
  return lc.find("ns") != std::string::npos;
}

enum class ColRole { Timestamp, Wx, Wy, Wz, Ax, Ay, Az, Unknown };

ColRole role_of_euroc(const std::string& lc) {
  if (is_euroc_timestamp_header(lc)) return ColRole::Timestamp;
  const std::string key = strip_bracket_unit_suffix(lc);
  if (key == "w_rs_s_x") return ColRole::Wx;
  if (key == "w_rs_s_y") return ColRole::Wy;
  if (key == "w_rs_s_z") return ColRole::Wz;
  if (key == "a_rs_s_x") return ColRole::Ax;
  if (key == "a_rs_s_y") return ColRole::Ay;
  if (key == "a_rs_s_z") return ColRole::Az;
  return ColRole::Unknown;
}

struct EurocImuHeaderLayout {
  int idx_t = -1, idx_wx = -1, idx_wy = -1, idx_wz = -1;
  int idx_ax = -1, idx_ay = -1, idx_az = -1;
};

::mscal::Expected<EurocImuHeaderLayout> resolve_euroc_header(
    const std::vector<std::string>& cols,
    const std::string&              path,
    int                             line_no) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  EurocImuHeaderLayout h;
  for (std::size_t i = 0; i < cols.size(); ++i) {
    const std::string lc = normalize_header_cell(cols[i]);
    switch (role_of_euroc(lc)) {
      case ColRole::Timestamp:
        if (h.idx_t >= 0) {
          return Status::fail(ErrorCode::ImuCsvHeaderInvalid,
              path + ":" + std::to_string(line_no) + ": duplicate timestamp column");
        }
        h.idx_t = static_cast<int>(i);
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
    return idx < 0 ? std::string{what} : std::string{};
  };
  std::vector<std::string> missing_cols;
  for (auto m : {missing(h.idx_t, "#timestamp [ns]"),
                 missing(h.idx_wx, "w_RS_S_x"),
                 missing(h.idx_wy, "w_RS_S_y"),
                 missing(h.idx_wz, "w_RS_S_z"),
                 missing(h.idx_ax, "a_RS_S_x"),
                 missing(h.idx_ay, "a_RS_S_y"),
                 missing(h.idx_az, "a_RS_S_z")}) {
    if (!m.empty()) missing_cols.push_back(m);
  }
  if (!missing_cols.empty()) {
    std::string msg = path + ":" + std::to_string(line_no) +
                      ": EuRoC IMU CSV header missing required columns: ";
    for (std::size_t i = 0; i < missing_cols.size(); ++i) {
      if (i) msg += ", ";
      msg += missing_cols[i];
    }
    return Status::fail(ErrorCode::ImuCsvHeaderInvalid, msg);
  }
  return h;
}

bool first_line_is_euroc_imu_header(const std::string& line) {
  if (is_blank(line)) return false;
  if (line.find(',') == std::string::npos) return false;
  auto layout = resolve_euroc_header(split_csv(line), "<sniff>", 1);
  return layout.ok();
}

bool parse_int64_ns(const std::string& s, std::int64_t& out) {
  if (s.empty()) return false;
  errno           = 0;
  const char* c   = s.c_str();
  char*       end = nullptr;
  const long long v = std::strtoll(c, &end, 10);
  if (end == c || errno == ERANGE) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  out = static_cast<std::int64_t>(v);
  return true;
}

bool parse_double(const std::string& s, double& out) {
  if (s.empty()) return false;
  errno           = 0;
  const char* c   = s.c_str();
  char*       end = nullptr;
  out             = std::strtod(c, &end);
  if (end == c) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  return std::isfinite(out);
}

fs::path resolve_csv_path(const fs::path& input_path, std::error_code& ec) {
  if (!fs::exists(input_path, ec) || ec) return {};
  if (fs::is_regular_file(input_path, ec) && !ec) return input_path;
  if (fs::is_directory(input_path, ec) && !ec) {
    return input_path / "data.csv";
  }
  return {};
}

std::vector<std::string> read_non_blank_lines(const fs::path& csv_path) {
  std::vector<std::string> lines;
  std::ifstream in{csv_path};
  std::string line;
  while (std::getline(in, line)) {
    if (!is_blank(line)) lines.push_back(line);
  }
  return lines;
}

double compute_median_dt_s(const std::vector<::mscal::ImuSample>& samples) {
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
                   dts.begin() + static_cast<std::ptrdiff_t>(mid), dts.end());
  return dts[mid];
}

::mscal::Expected<common::ImuDatasetLoad> parse_euroc_imu_csv_stream(
    std::istream&            in,
    const std::string&       diagnostic_path,
    const ::mscal::SensorId& sensor_id) {
  using ::mscal::ErrorCode;
  using ::mscal::ImuSample;
  using ::mscal::Status;
  using ::mscal::Timestamp;
  using ::mscal::Vec3;

  common::ImuDatasetLoad out;
  out.dataset.sensor_id            = sensor_id;
  out.metadata.adapter_name        = kAdapterName;
  out.metadata.detected_format     = kFormatName;
  out.metadata.input_path          = diagnostic_path;
  out.metadata.timestamp_unit_inferred = "ns";

  std::string line;
  int         line_no        = 0;
  bool        header_parsed  = false;
  EurocImuHeaderLayout layout;
  std::optional<std::int64_t> prev_ts;

  while (std::getline(in, line)) {
    ++line_no;
    if (is_blank(line)) continue;
    while (!line.empty() && line.back() == '\r') line.pop_back();

    auto cols = split_csv(line);

    if (!header_parsed) {
      auto h = resolve_euroc_header(cols, diagnostic_path, line_no);
      if (!h.ok()) return h.error();
      layout        = h.value();
      header_parsed = true;
      continue;
    }

    const int need_cols =
        std::max({layout.idx_t, layout.idx_wx, layout.idx_wy, layout.idx_wz,
                  layout.idx_ax, layout.idx_ay, layout.idx_az}) +
        1;
    if (static_cast<int>(cols.size()) < need_cols) {
      return Status::fail(ErrorCode::ImuCsvRowInvalid,
          diagnostic_path + ":" + std::to_string(line_no) +
              ": row has too few columns");
    }

    std::int64_t ts_ns = 0;
    if (!parse_int64_ns(cols[static_cast<std::size_t>(layout.idx_t)], ts_ns)) {
      return Status::fail(ErrorCode::ImuCsvRowInvalid,
          diagnostic_path + ":" + std::to_string(line_no) +
              ": invalid timestamp (expected integer nanoseconds)");
    }

    double wx = 0, wy = 0, wz = 0, ax = 0, ay = 0, az = 0;
    auto parse_col = [&](int idx, double& v, const char* what) -> Status {
      if (!parse_double(cols[static_cast<std::size_t>(idx)], v)) {
        return Status::fail(ErrorCode::ImuCsvRowInvalid,
            diagnostic_path + ":" + std::to_string(line_no) +
                ": non-numeric value in column '" + what + "'");
      }
      if (!std::isfinite(v)) {
        return Status::fail(ErrorCode::ImuCsvRowInvalid,
            diagnostic_path + ":" + std::to_string(line_no) +
                ": non-finite value in column '" + what + "'");
      }
      return {};
    };
    for (auto s : {parse_col(layout.idx_wx, wx, "w_RS_S_x"),
                   parse_col(layout.idx_wy, wy, "w_RS_S_y"),
                   parse_col(layout.idx_wz, wz, "w_RS_S_z"),
                   parse_col(layout.idx_ax, ax, "a_RS_S_x"),
                   parse_col(layout.idx_ay, ay, "a_RS_S_y"),
                   parse_col(layout.idx_az, az, "a_RS_S_z")}) {
      if (!s.ok()) return s;
    }

    if (prev_ts) {
      if (ts_ns == *prev_ts) {
        return Status::fail(ErrorCode::DatasetError,
            diagnostic_path + ":" + std::to_string(line_no) +
                ": duplicate timestamp");
      }
      if (ts_ns < *prev_ts) {
        return Status::fail(ErrorCode::DatasetError,
            diagnostic_path + ":" + std::to_string(line_no) +
                ": non-monotonic timestamp");
      }
    }
    prev_ts = ts_ns;

    ImuSample sample;
    sample.t          = Timestamp::from_nanoseconds(ts_ns);
    sample.gyro_rad_s = Vec3{wx, wy, wz};
    sample.accel_m_s2 = Vec3{ax, ay, az};
    out.dataset.samples.push_back(sample);
  }

  if (!header_parsed) {
    return Status::fail(ErrorCode::ImuCsvHeaderInvalid,
        diagnostic_path + ": EuRoC IMU CSV is empty (no header found)");
  }
  if (out.dataset.samples.empty()) {
    return Status::fail(ErrorCode::DatasetError,
        diagnostic_path + ": EuRoC IMU CSV has a header but no data rows");
  }

  out.dataset.metadata.source_path        = diagnostic_path;
  out.dataset.metadata.inferred_time_unit = ::mscal::TimeUnit::Nanoseconds;
  out.dataset.metadata.row_count =
      static_cast<std::int64_t>(out.dataset.samples.size());
  const double median_dt = compute_median_dt_s(out.dataset.samples);
  out.dataset.metadata.inferred_sample_rate_hz =
      (median_dt > 0.0) ? (1.0 / median_dt) : 0.0;

  return out;
}

}  // namespace

std::string EurocImuReader::format_name() const { return kFormatName; }

bool sniff_euroc_imu(const fs::path& input_path) noexcept {
  try {
    std::error_code ec;
    if (!fs::exists(input_path, ec) || ec) return false;

    fs::path csv_path;
    if (fs::is_directory(input_path, ec) && !ec) {
      csv_path = input_path / "data.csv";
      if (!fs::is_regular_file(csv_path, ec) || ec) return false;
    } else if (fs::is_regular_file(input_path, ec) && !ec) {
      const std::string name = to_lower(input_path.filename().string());
      if (name != "data.csv" && input_path.extension() != ".csv") {
        return false;
      }
      csv_path = input_path;
    } else {
      return false;
    }

    const auto lines = read_non_blank_lines(csv_path);
    if (lines.empty()) return false;
    return first_line_is_euroc_imu_header(lines.front());
  } catch (...) {
    return false;
  }
}

::mscal::Expected<common::ImuDatasetLoad> EurocImuReader::read(
    const common::ImuDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::SensorId;
  using ::mscal::SensorKind;
  using ::mscal::Status;

  std::error_code ec;
  const fs::path csv_path = resolve_csv_path(config.input_path, ec);
  if (csv_path.empty()) {
    if (!fs::exists(config.input_path, ec) || ec) {
      return Status::fail(ErrorCode::IoError,
          "euroc_imu: input not found: " + config.input_path.string());
    }
    if (fs::is_directory(config.input_path, ec) && !ec) {
      return Status::fail(ErrorCode::DatasetError,
          "euroc_imu: missing data.csv in " + config.input_path.string());
    }
    return Status::fail(ErrorCode::DatasetError,
        "euroc_imu: input is not a EuRoC imu0 directory or data.csv file");
  }

  std::ifstream in{csv_path};
  if (!in) {
    return Status::fail(ErrorCode::IoError,
        "euroc_imu: cannot open " + csv_path.string());
  }

  const SensorId sid{SensorKind::Imu, config.sensor_id};
  const std::string diag_path = config.input_path.string();
  return parse_euroc_imu_csv_stream(in, diag_path, sid);
}

void register_euroc_imu_adapter(common::ImuAdapterRegistry& registry) {
  common::ImuAdapterRegistry::Entry e;
  e.name        = kFormatName;
  e.description =
      "EuRoC MAV IMU CSV (mav0/imu0/data.csv, w_RS_S_*/a_RS_S_ columns, ns)";
  e.factory = []() -> std::unique_ptr<common::IImuDatasetReader> {
    return std::make_unique<EurocImuReader>();
  };
  e.sniff = [](const fs::path& p) { return sniff_euroc_imu(p); };
  registry.register_adapter(std::move(e));
}

}  // namespace mscal::adapters::euroc_imu

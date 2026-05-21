#include "mscal/adapters/camera_image_folder/camera_timestamp_sidecar.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "mscal/adapters/common/imu_diagnostics_builder.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/time/time_unit.hpp"

namespace mscal::adapters::camera_image_folder {
namespace {

namespace common = ::mscal::adapters::common;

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

bool parse_double(const std::string& s, double& out) {
  if (s.empty()) return false;
  const char* c   = s.c_str();
  char*       end = nullptr;
  errno           = 0;
  out             = std::strtod(c, &end);
  if (end == c) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  return std::isfinite(out);
}

std::string normalize_path_key(std::string key) {
  key = trim(key);
  for (auto& c : key) {
    if (c == '\\') c = '/';
  }
  return key;
}

enum class FilenameCol { Match, Missing };
enum class TimeCol { Match, Missing };

bool is_filename_col(const std::string& lc) {
  return lc == "filename" || lc == "file" || lc == "image" ||
         lc == "image_path" || lc == "path";
}

bool is_time_col(const std::string& lc) {
  return lc == "t" || lc == "timestamp" || lc == "time" ||
         lc == "time_s" || lc == "timestamp_ns";
}

::mscal::TimeUnit infer_time_unit_from_values(
    const std::vector<double>& raw,
    const std::string&         header_lc) {
  using ::mscal::TimeUnit;
  if (header_lc == "timestamp_ns") return TimeUnit::Nanoseconds;
  if (header_lc == "time_s") return TimeUnit::Seconds;
  if (raw.empty()) return TimeUnit::Seconds;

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

void insert_keys(CameraTimestampSidecarTable& table,
                 const std::string&           raw_filename,
                 ::mscal::Timestamp           t) {
  const std::string norm = normalize_path_key(raw_filename);
  table.timestamps_ns[norm] = t;
  const auto slash = norm.find_last_of('/');
  const std::string base =
      (slash == std::string::npos) ? norm : norm.substr(slash + 1);
  if (!base.empty() && base != norm) {
    table.timestamps_ns[base] = t;
  }
}

struct SidecarRow {
  std::string filename_raw;
  std::string filename_key;
  double      raw_time{0.0};
  int         line_no{0};
};

}  // namespace

::mscal::Expected<CameraTimestampSidecarTable> load_camera_timestamp_sidecar(
    const std::filesystem::path& sidecar_path) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;
  using ::mscal::Timestamp;
  using ::mscal::TimeUnit;

  std::ifstream in{sidecar_path};
  if (!in) {
    return Status::fail(ErrorCode::DatasetError,
                        "image_folder: timestamp sidecar not found: " +
                            sidecar_path.string());
  }

  std::vector<std::string> lines;
  std::string              line;
  while (std::getline(in, line)) {
    if (!is_blank(line)) lines.push_back(line);
  }
  if (lines.empty()) {
    return Status::fail(ErrorCode::ParseError,
                        "image_folder: timestamp sidecar has no header");
  }

  const auto header_cols = split_csv(lines.front());
  if (header_cols.empty()) {
    return Status::fail(ErrorCode::ParseError,
                        "image_folder: timestamp sidecar empty header");
  }

  int         idx_file = -1;
  int         idx_time = -1;
  std::string time_header_lc;
  for (std::size_t i = 0; i < header_cols.size(); ++i) {
    const std::string lc = to_lower(header_cols[i]);
    if (is_filename_col(lc)) {
      if (idx_file >= 0) {
        return Status::fail(ErrorCode::ParseError,
                            "image_folder: timestamp sidecar duplicate "
                            "filename column");
      }
      idx_file = static_cast<int>(i);
    }
    if (is_time_col(lc)) {
      if (idx_time >= 0) {
        return Status::fail(ErrorCode::ParseError,
                            "image_folder: timestamp sidecar duplicate "
                            "timestamp column");
      }
      idx_time       = static_cast<int>(i);
      time_header_lc = lc;
    }
  }

  if (idx_file < 0) {
    return Status::fail(ErrorCode::ParseError,
                        "image_folder: timestamp sidecar missing filename "
                        "column");
  }
  if (idx_time < 0) {
    return Status::fail(ErrorCode::ParseError,
                        "image_folder: timestamp sidecar missing timestamp "
                        "column");
  }

  const int need_cols = std::max(idx_file, idx_time) + 1;
  std::vector<SidecarRow> rows;
  rows.reserve(lines.size() - 1);

  int header_line_no = 1;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    const int line_no = header_line_no + static_cast<int>(i);
    const auto cols   = split_csv(lines[i]);
    if (static_cast<int>(cols.size()) < need_cols) {
      return Status::fail(
          ErrorCode::ParseError,
          "image_folder: timestamp sidecar " + sidecar_path.string() + ":" +
              std::to_string(line_no) + ": row has too few columns");
    }

    SidecarRow row;
    row.line_no        = line_no;
    row.filename_raw = cols[static_cast<std::size_t>(idx_file)];
    row.filename_key = normalize_path_key(row.filename_raw);
    if (row.filename_key.empty()) {
      return Status::fail(ErrorCode::ParseError,
                          "image_folder: timestamp sidecar " +
                              sidecar_path.string() + ":" +
                              std::to_string(line_no) + ": empty filename");
    }
    if (!parse_double(cols[static_cast<std::size_t>(idx_time)], row.raw_time)) {
      return Status::fail(
          ErrorCode::ParseError,
          "image_folder: timestamp sidecar " + sidecar_path.string() + ":" +
              std::to_string(line_no) + ": non-numeric timestamp");
    }
    rows.push_back(row);
  }

  std::unordered_set<std::string> seen_filenames;
  for (const auto& row : rows) {
    if (seen_filenames.count(row.filename_key)) {
      return Status::fail(
          ErrorCode::ParseError,
          "image_folder: timestamp sidecar " + sidecar_path.string() + ":" +
              std::to_string(row.line_no) + ": duplicate filename '" +
              row.filename_key + "'");
    }
    seen_filenames.insert(row.filename_key);
  }

  std::vector<double> raw_times;
  raw_times.reserve(rows.size());
  for (const auto& row : rows) raw_times.push_back(row.raw_time);

  const TimeUnit unit = infer_time_unit_from_values(raw_times, time_header_lc);

  CameraTimestampSidecarTable table;
  table.timestamp_unit_inferred = common::time_unit_label(unit);
  table.unit_inferred_from_values =
      (time_header_lc != "timestamp_ns" && time_header_lc != "time_s");

  std::unordered_set<std::int64_t> seen_ns;
  for (const auto& row : rows) {
    const Timestamp t = Timestamp::from_value(row.raw_time, unit);
    const auto      ns = t.nanoseconds();
    if (seen_ns.count(ns)) {
      return Status::fail(ErrorCode::ParseError,
                          "image_folder: timestamp sidecar duplicate "
                          "timestamp value");
    }
    seen_ns.insert(ns);
    insert_keys(table, row.filename_raw, t);
    table.sidecar_row_keys.insert(row.filename_key);
  }

  return table;
}

bool lookup_timestamp_in_sidecar(
    const CameraTimestampSidecarTable& table,
    const std::filesystem::path&       image_path,
    const std::filesystem::path&       image_dir,
    ::mscal::Timestamp&                out) {
  const auto try_key = [&](const std::string& key) -> bool {
    const auto it = table.timestamps_ns.find(key);
    if (it == table.timestamps_ns.end()) return false;
    out = it->second;
    return true;
  };

  const std::string base = image_path.filename().string();
  if (try_key(base)) return true;

  std::error_code ec;
  const auto rel = std::filesystem::relative(image_path, image_dir, ec);
  if (!ec && !rel.empty()) {
    const std::string rel_s = rel.generic_string();
    if (try_key(rel_s)) return true;
    if (try_key(normalize_path_key(rel_s))) return true;
  }

  return false;
}

}  // namespace mscal::adapters::camera_image_folder

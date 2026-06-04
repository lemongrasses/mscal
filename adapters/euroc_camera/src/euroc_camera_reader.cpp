#include "mscal/adapters/euroc_camera/euroc_camera_reader.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/image_ref.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::euroc_camera {
namespace fs = std::filesystem;

namespace {

constexpr const char* kAdapterName = "euroc_camera";
constexpr const char* kFormatName  = "euroc_camera";
constexpr const char* kTimestampSource = "euroc_data_csv";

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

bool is_euroc_camera_timestamp_header(const std::string& lc) {
  if (lc == "timestamp_ns") return true;
  if (lc.rfind("timestamp", 0) != 0) return false;
  return lc.find("ns") != std::string::npos;
}

bool is_filename_header(const std::string& lc) {
  return lc == "filename";
}

bool is_supported_extension(const std::string& ext_lower) {
  return ext_lower == ".png" || ext_lower == ".jpg" || ext_lower == ".jpeg" ||
         ext_lower == ".bmp" || ext_lower == ".tif" || ext_lower == ".tiff";
}

::mscal::ImageFormat format_from_extension(const std::string& ext_lower) {
  if (ext_lower == ".png") return ::mscal::ImageFormat::Png;
  if (ext_lower == ".jpg" || ext_lower == ".jpeg") return ::mscal::ImageFormat::Jpeg;
  if (ext_lower == ".bmp") return ::mscal::ImageFormat::Bmp;
  if (ext_lower == ".tif" || ext_lower == ".tiff") return ::mscal::ImageFormat::Tiff;
  return ::mscal::ImageFormat::Unknown;
}

bool parse_int64_ns(const std::string& s, std::int64_t& out) {
  if (s.empty()) return false;
  errno                 = 0;
  const char* c         = s.c_str();
  char*       end       = nullptr;
  const long long v     = std::strtoll(c, &end, 10);
  if (end == c || errno == ERANGE) return false;
  while (*end != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*end))) return false;
    ++end;
  }
  out = static_cast<std::int64_t>(v);
  return true;
}

struct EurocCameraCsvLayout {
  int idx_ts   = -1;
  int idx_file = -1;
};

::mscal::Expected<EurocCameraCsvLayout> resolve_camera_csv_header(
    const std::vector<std::string>& cols,
    const std::string&              path,
    int                             line_no) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  EurocCameraCsvLayout h;
  for (std::size_t i = 0; i < cols.size(); ++i) {
    const std::string lc = normalize_header_cell(cols[i]);
    if (is_euroc_camera_timestamp_header(lc)) {
      if (h.idx_ts >= 0) {
        return Status::fail(ErrorCode::ParseError,
            path + ":" + std::to_string(line_no) +
                ": duplicate timestamp column");
      }
      h.idx_ts = static_cast<int>(i);
    } else if (is_filename_header(lc)) {
      if (h.idx_file >= 0) {
        return Status::fail(ErrorCode::ParseError,
            path + ":" + std::to_string(line_no) +
                ": duplicate filename column");
      }
      h.idx_file = static_cast<int>(i);
    }
  }
  if (h.idx_ts < 0) {
    return Status::fail(ErrorCode::ParseError,
        path + ":" + std::to_string(line_no) +
            ": missing EuRoC timestamp column (#timestamp [ns])");
  }
  if (h.idx_file < 0) {
    return Status::fail(ErrorCode::ParseError,
        path + ":" + std::to_string(line_no) + ": missing filename column");
  }
  return h;
}

bool first_csv_line_is_euroc_camera_header(const std::string& line) {
  if (is_blank(line)) return false;
  const auto cols = split_csv(line);
  if (cols.size() < 2) return false;
  auto layout = resolve_camera_csv_header(cols, "<sniff>", 1);
  return layout.ok();
}

std::vector<std::string> read_non_blank_csv_lines(const fs::path& csv_path) {
  std::vector<std::string> lines;
  std::ifstream in{csv_path};
  std::string line;
  while (std::getline(in, line)) {
    if (!is_blank(line)) lines.push_back(line);
  }
  return lines;
}

std::unordered_set<std::string> list_image_basenames_in_data_dir(
    const fs::path& data_dir) {
  std::unordered_set<std::string> names;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(data_dir, ec)) {
    if (ec) break;
    std::string ext_lower;
    if (!entry.is_regular_file(ec) || ec) continue;
    ext_lower = to_lower(entry.path().extension().string());
    if (is_supported_extension(ext_lower)) {
      names.insert(entry.path().filename().string());
    }
  }
  return names;
}

std::size_t count_ignored_non_image_files(const fs::path& data_dir) {
  std::size_t ignored = 0;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(data_dir, ec)) {
    if (ec) break;
    if (!entry.is_regular_file(ec) || ec) continue;
    const auto ext = to_lower(entry.path().extension().string());
    if (!is_supported_extension(ext)) ++ignored;
  }
  return ignored;
}

}  // namespace

bool sniff_euroc_camera(const fs::path& input_path) {
  std::error_code ec;
  if (!fs::exists(input_path, ec) || ec) return false;
  if (!fs::is_directory(input_path, ec) || ec) return false;

  const fs::path csv_path = input_path / "data.csv";
  const fs::path data_dir = input_path / "data";
  if (!fs::is_regular_file(csv_path, ec) || ec) return false;
  if (!fs::is_directory(data_dir, ec) || ec) return false;

  const auto lines = read_non_blank_csv_lines(csv_path);
  if (lines.empty()) return false;
  return first_csv_line_is_euroc_camera_header(lines.front());
}

std::string EurocCameraReader::format_name() const { return kFormatName; }

bool EurocCameraReader::sniff(const fs::path& input_path) const {
  return sniff_euroc_camera(input_path);
}

::mscal::Expected<common::CameraDataset> EurocCameraReader::read(
    const common::CameraDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::CameraFrame;
  using ::mscal::Status;
  using ::mscal::Timestamp;

  const fs::path cam_dir = config.input_path;
  std::error_code ec;

  if (cam_dir.empty() || !fs::exists(cam_dir, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "euroc_camera: input path not found: " +
                            cam_dir.string());
  }
  if (!fs::is_directory(cam_dir, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "euroc_camera: input path is not a directory: " +
                            cam_dir.string());
  }

  if (config.timestamp_source) {
    const std::string ts_src = to_lower(trim(*config.timestamp_source));
    if (!ts_src.empty() && ts_src != "none") {
      return Status::fail(ErrorCode::InvalidArgument,
          "euroc_camera: timestamp_source is not used (timestamps come from "
          "data.csv); omit --timestamp-source / --timestamp-file");
    }
  }
  if (config.timestamp_file && !config.timestamp_file->empty()) {
    return Status::fail(ErrorCode::InvalidArgument,
        "euroc_camera: timestamp_file is not used (timestamps come from "
        "data.csv)");
  }

  const fs::path csv_path = cam_dir / "data.csv";
  const fs::path data_dir = cam_dir / "data";

  if (!fs::is_regular_file(csv_path, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "euroc_camera: missing data.csv in " + cam_dir.string());
  }
  if (!fs::is_directory(data_dir, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "euroc_camera: missing data/ directory in " +
                            cam_dir.string());
  }

  const auto lines = read_non_blank_csv_lines(csv_path);
  if (lines.empty()) {
    return Status::fail(ErrorCode::ParseError,
                        "euroc_camera: data.csv is empty: " + csv_path.string());
  }

  auto header = resolve_camera_csv_header(split_csv(lines.front()),
                                          csv_path.string(), 1);
  if (!header.ok()) return header.error();
  const EurocCameraCsvLayout layout = header.value();

  const int need_cols = std::max(layout.idx_ts, layout.idx_file) + 1;
  std::unordered_set<std::string> csv_filenames;
  std::vector<std::pair<std::int64_t, std::string>> rows;
  rows.reserve(lines.size() - 1);

  int header_line_no = 1;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    const int line_no = header_line_no + static_cast<int>(i);
    const auto cols   = split_csv(lines[i]);
    if (static_cast<int>(cols.size()) < need_cols) {
      return Status::fail(ErrorCode::ParseError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": row has too few columns");
    }

    std::int64_t ts_ns = 0;
    if (!parse_int64_ns(cols[static_cast<std::size_t>(layout.idx_ts)], ts_ns)) {
      return Status::fail(ErrorCode::ParseError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": invalid timestamp (expected integer nanoseconds)");
    }

    const std::string filename_raw =
        cols[static_cast<std::size_t>(layout.idx_file)];
    if (filename_raw.empty()) {
      return Status::fail(ErrorCode::ParseError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": empty filename");
    }

    const std::string ext = to_lower(fs::path{filename_raw}.extension().string());
    if (!is_supported_extension(ext)) {
      return Status::fail(ErrorCode::DatasetError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": unsupported image extension in filename '" + filename_raw +
              "'");
    }

    if (!csv_filenames.insert(filename_raw).second) {
      return Status::fail(ErrorCode::DatasetError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": duplicate filename in CSV");
    }

    if (!rows.empty() && ts_ns <= rows.back().first) {
      if (ts_ns == rows.back().first) {
        return Status::fail(ErrorCode::DatasetError,
            csv_path.string() + ":" + std::to_string(line_no) +
                ": duplicate timestamp");
      }
      return Status::fail(ErrorCode::DatasetError,
          csv_path.string() + ":" + std::to_string(line_no) +
              ": non-monotonic timestamp in CSV order");
    }

    rows.emplace_back(ts_ns, filename_raw);
  }

  if (rows.empty()) {
    return Status::fail(ErrorCode::DatasetError,
                        "euroc_camera: data.csv has no data rows");
  }

  common::CameraDataset ds;
  ds.sensor_id = ::mscal::SensorId{::mscal::SensorKind::Camera, config.sensor_id};
  ds.metadata.adapter_name            = kAdapterName;
  ds.metadata.detected_format         = kFormatName;
  ds.metadata.input_path              = fs::absolute(cam_dir, ec).string();
  if (ec) ds.metadata.input_path = cam_dir.string();
  ds.metadata.timestamp_source        = std::string{kTimestampSource};
  ds.metadata.timestamp_file          = csv_path.string();
  ds.metadata.timestamp_unit_inferred = std::string{"ns"};
  ds.metadata.frame_count             = static_cast<std::int64_t>(rows.size());

  const std::size_t ignored = count_ignored_non_image_files(data_dir);
  if (ignored > 0) {
    ds.metadata.warnings.push_back(
        "ignored " + std::to_string(ignored) +
        " unsupported file(s) in data/");
  }

  ds.frames.reserve(rows.size());
  for (const auto& [ts_ns, filename] : rows) {
    const fs::path img_path = data_dir / filename;
    if (!fs::is_regular_file(img_path, ec) || ec) {
      return Status::fail(ErrorCode::DatasetError,
          "euroc_camera: missing image for CSV row: " + img_path.string());
    }

    CameraFrame frame;
    frame.camera_id      = ds.sensor_id;
    frame.t              = Timestamp::from_nanoseconds(ts_ns);
    frame.image.path     = fs::absolute(img_path, ec).string();
    if (ec) frame.image.path = img_path.string();
    frame.image.format   =
        format_from_extension(to_lower(fs::path{filename}.extension().string()));
    ds.frames.push_back(frame);
  }

  std::unordered_set<std::string> disk_images =
      list_image_basenames_in_data_dir(data_dir);
  std::size_t orphan_count = 0;
  for (const auto& name : disk_images) {
    if (csv_filenames.find(name) == csv_filenames.end()) {
      ++orphan_count;
    }
  }
  if (orphan_count > 0) {
    ds.metadata.warnings.push_back("orphan_image_files: " +
                                   std::to_string(orphan_count));
  }

  return ds;
}

void register_euroc_camera_adapter(common::CameraAdapterRegistry& registry) {
  common::CameraAdapterRegistry::Entry e;
  e.name        = kFormatName;
  e.description =
      "EuRoC MAV camera directory (data.csv + data/ images, ns timestamps)";
  e.factory = []() -> std::unique_ptr<common::ICameraDatasetReader> {
    return std::make_unique<EurocCameraReader>();
  };
  e.sniff = [](const fs::path& p) { return sniff_euroc_camera(p); };
  registry.register_adapter(std::move(e));
}

}  // namespace mscal::adapters::euroc_camera

#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

#include "mscal/adapters/camera_image_folder/camera_timestamp_sidecar.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/image_ref.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::camera_image_folder {
namespace fs = std::filesystem;

namespace {

constexpr const char* kAdapterName = "camera_image_folder";
constexpr const char* kFormatName  = "image_folder";
constexpr const char* kTimestampWarning = "timestamps_not_provided";

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

std::string trim_copy(const std::string& s) {
  std::size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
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

bool is_regular_image_file(const fs::directory_entry& entry,
                           std::string* ext_lower_out) {
  std::error_code ec;
  if (!entry.is_regular_file(ec) || ec) return false;
  const auto ext = to_lower(entry.path().extension().string());
  if (!is_supported_extension(ext)) return false;
  if (ext_lower_out) *ext_lower_out = ext;
  return true;
}

std::vector<fs::path> list_image_files(const fs::path& dir) {
  std::vector<fs::path> images;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (ec) break;
    if (is_regular_image_file(entry, nullptr)) {
      images.push_back(entry.path());
    }
  }
  std::sort(images.begin(), images.end(),
            [](const fs::path& a, const fs::path& b) {
              return a.filename().string() < b.filename().string();
            });
  return images;
}

std::size_t count_ignored_files(const fs::path& dir) {
  std::size_t ignored = 0;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(dir, ec)) {
    if (ec) break;
    if (!entry.is_regular_file(ec) || ec) continue;
    const auto ext = to_lower(entry.path().extension().string());
    if (!is_supported_extension(ext)) ++ignored;
  }
  return ignored;
}

void erase_matched_sidecar_keys(
    std::unordered_set<std::string>& unmatched,
    const fs::path&                  image_path,
    const fs::path&                  image_dir) {
  const auto erase_if = [&](const std::string& key) {
    unmatched.erase(key);
  };
  erase_if(image_path.filename().string());
  std::error_code ec;
  const auto rel = fs::relative(image_path, image_dir, ec);
  if (!ec && !rel.empty()) {
    erase_if(rel.generic_string());
  }
}

}  // namespace

bool sniff_camera_image_folder(const fs::path& input_path) {
  std::error_code ec;
  if (!fs::exists(input_path, ec) || ec) return false;
  if (!fs::is_directory(input_path, ec) || ec) return false;
  for (const auto& entry : fs::directory_iterator(input_path, ec)) {
    if (ec) return false;
    if (is_regular_image_file(entry, nullptr)) return true;
  }
  return false;
}

std::string CameraImageFolderReader::format_name() const {
  return kFormatName;
}

bool CameraImageFolderReader::sniff(const fs::path& input_path) const {
  return sniff_camera_image_folder(input_path);
}

::mscal::Expected<common::CameraDataset> CameraImageFolderReader::read(
    const common::CameraDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;
  using ::mscal::Timestamp;

  const fs::path dir = config.input_path;
  std::error_code ec;

  if (dir.empty() || !fs::exists(dir, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "image_folder: input path not found: " +
                            dir.string());
  }

  if (!fs::is_directory(dir, ec) || ec) {
    return Status::fail(ErrorCode::DatasetError,
                        "image_folder: input path is not a directory: " +
                            dir.string());
  }

  const auto images = list_image_files(dir);
  if (images.empty()) {
    common::CameraDataset empty;
    empty.metadata.adapter_name    = kAdapterName;
    empty.metadata.detected_format = kFormatName;
    empty.metadata.input_path        = dir.string();
    empty.metadata.rejection_reasons.push_back(
        "no supported image files in directory");
    return Status::fail(ErrorCode::DatasetError,
                        "image_folder: directory contains no supported "
                        "image files (.png, .jpg, .jpeg, .bmp, .tif, .tiff)");
  }

  const std::string ts_source =
      config.timestamp_source
          ? to_lower(trim_copy(*config.timestamp_source))
          : std::string{};

  if (!ts_source.empty() && ts_source != "none" && ts_source != "sidecar_csv") {
    return Status::fail(ErrorCode::InvalidArgument,
                        "image_folder: unsupported timestamp_source '" +
                            *config.timestamp_source +
                            "' (supported: none, sidecar_csv)");
  }

  const bool use_sidecar = (ts_source == "sidecar_csv");
  std::optional<CameraTimestampSidecarTable> sidecar;

  if (use_sidecar) {
    if (!config.timestamp_file || config.timestamp_file->empty()) {
      return Status::fail(ErrorCode::InvalidArgument,
                          "image_folder: timestamp_source=sidecar_csv "
                          "requires timestamp_file");
    }
    auto loaded = load_camera_timestamp_sidecar(*config.timestamp_file);
    if (!loaded.ok()) return loaded.error();
    sidecar = loaded.value();
  }

  const std::size_t ignored = count_ignored_files(dir);

  common::CameraDataset ds;
  ds.sensor_id = ::mscal::SensorId{::mscal::SensorKind::Camera, config.sensor_id};
  ds.metadata.adapter_name     = kAdapterName;
  ds.metadata.detected_format  = kFormatName;
  ds.metadata.input_path       = fs::absolute(dir, ec).string();
  if (ec) ds.metadata.input_path = dir.string();
  ds.metadata.frame_count      = static_cast<std::int64_t>(images.size());

  if (!use_sidecar) {
    ds.metadata.warnings.push_back(kTimestampWarning);
  } else {
    ds.metadata.timestamp_source         = std::string{"sidecar_csv"};
    ds.metadata.timestamp_file           = config.timestamp_file->string();
    ds.metadata.timestamp_unit_inferred  = sidecar->timestamp_unit_inferred;
    if (sidecar->unit_inferred_from_values) {
      ds.metadata.warnings.push_back(
          "timestamp unit inferred as " + sidecar->timestamp_unit_inferred);
    }
  }

  if (ignored > 0) {
    ds.metadata.warnings.push_back(
        "ignored " + std::to_string(ignored) +
        " unsupported file(s) in directory");
  }

  std::unordered_set<std::string> unmatched_sidecar;
  if (use_sidecar) {
    unmatched_sidecar = sidecar->sidecar_row_keys;
  }

  ds.frames.reserve(images.size());
  for (std::size_t i = 0; i < images.size(); ++i) {
    const auto& img_path = images[i];
    const auto ext       = to_lower(img_path.extension().string());

    ::mscal::CameraFrame frame;
    frame.camera_id = ds.sensor_id;
    frame.image.path   = fs::absolute(img_path, ec).string();
    if (ec) frame.image.path = img_path.string();
    frame.image.format = format_from_extension(ext);

    if (use_sidecar) {
      Timestamp t;
      if (!lookup_timestamp_in_sidecar(*sidecar, img_path, dir, t)) {
        ds.metadata.rejection_reasons.push_back(
            "missing timestamp for image: " + img_path.filename().string());
        return Status::fail(
            ErrorCode::DatasetError,
            "image_folder: missing timestamp for accepted image '" +
                img_path.filename().string() + "'");
      }
      frame.t = t;
      erase_matched_sidecar_keys(unmatched_sidecar, img_path, dir);
    } else {
      frame.t = Timestamp::from_nanoseconds(static_cast<std::int64_t>(i));
    }

    ds.frames.push_back(frame);
  }

  if (use_sidecar) {
    if (!unmatched_sidecar.empty()) {
      ds.metadata.warnings.push_back(
          "ignored " + std::to_string(unmatched_sidecar.size()) +
          " sidecar row(s) for unknown image files");
    }

    for (std::size_t i = 1; i < ds.frames.size(); ++i) {
      if (ds.frames[i].t.nanoseconds() < ds.frames[i - 1].t.nanoseconds()) {
        ds.metadata.rejection_reasons.push_back(
            "non-monotonic timestamps in sorted frame order");
        return Status::fail(ErrorCode::DatasetError,
                            "image_folder: non-monotonic timestamp in "
                            "sorted frame order");
      }
    }
  }

  return ds;
}

void register_camera_image_folder_adapter(common::CameraAdapterRegistry& registry) {
  common::CameraAdapterRegistry::Entry e;
  e.name        = kFormatName;
  e.description =
      "Camera image folder (.png, .jpg, .jpeg, .bmp, .tif, .tiff; optional "
      "timestamp sidecar CSV)";
  e.factory     = []() -> std::unique_ptr<common::ICameraDatasetReader> {
    return std::make_unique<CameraImageFolderReader>();
  };
  e.sniff       = [](const fs::path& p) {
    return sniff_camera_image_folder(p);
  };
  registry.register_adapter(std::move(e));
}

}  // namespace mscal::adapters::camera_image_folder

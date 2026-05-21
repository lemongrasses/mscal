#include "mscal/adapters/common/camera_adapter_registry.hpp"

#include <cctype>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::adapters::common {
namespace {

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(
        std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

std::string format_supported_list(
    const std::vector<std::string>& formats) {
  std::string out;
  for (std::size_t i = 0; i < formats.size(); ++i) {
    if (i) out += ", ";
    out += formats[i];
  }
  return out;
}

}  // namespace

void CameraAdapterRegistry::register_adapter(Entry entry) {
  entry.name = to_lower(entry.name);
  for (auto it = entries_.begin(); it != entries_.end(); ++it) {
    if (it->name == entry.name) {
      *it = std::move(entry);
      return;
    }
  }
  entries_.push_back(std::move(entry));
}

std::vector<std::string> CameraAdapterRegistry::supported_formats() const {
  std::vector<std::string> out;
  out.reserve(entries_.size() + 1);
  out.emplace_back("auto");
  for (const auto& e : entries_) out.push_back(e.name);
  return out;
}

bool CameraAdapterRegistry::has_adapter(
    const std::string& name) const noexcept {
  const std::string lc = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == lc) return true;
  }
  return false;
}

::mscal::Expected<std::unique_ptr<ICameraDatasetReader>>
CameraAdapterRegistry::create_reader(
    const CameraDataSourceConfig& config) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  const std::string requested = to_lower(config.requested_format.empty()
                                             ? std::string{"auto"}
                                             : config.requested_format);

  if (requested == "auto") {
    if (entries_.empty()) {
      return Status::fail(
          ErrorCode::InvalidArgument,
          "no camera adapters registered; cannot resolve --camera-format=auto");
    }
    for (const auto& e : entries_) {
      if (e.sniff && e.sniff(config.input_path)) {
        return e.factory();
      }
    }
    std::string msg = "could not auto-detect camera format for '" +
                      config.input_path.string() +
                      "'. Supported formats: " +
                      format_supported_list(supported_formats()) +
                      ". Pass --camera-format explicitly.";
    return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
  }

  for (const auto& e : entries_) {
    if (e.name == requested) return e.factory();
  }

  std::string msg = "unsupported camera format '" + config.requested_format +
                    "'. Supported formats: " +
                    format_supported_list(supported_formats()) + ".";
  return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
}

::mscal::Expected<CameraDataset> load_camera_dataset(
    const CameraAdapterRegistry&  registry,
    const CameraDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  std::error_code ec;
  if (!config.input_path.empty()) {
    const bool exists = std::filesystem::exists(config.input_path, ec);
    if (ec) {
      return Status::fail(ErrorCode::IoError,
          "cannot stat camera input '" + config.input_path.string() +
          "': " + ec.message());
    }
    if (!exists) {
      return Status::fail(ErrorCode::DatasetError,
          "camera input not found: " + config.input_path.string());
    }
  }

  auto reader = registry.create_reader(config);
  if (!reader.ok()) return reader.error();
  return reader.value()->read(config);
}

}  // namespace mscal::adapters::common

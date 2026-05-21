// Implementation of ImuAdapterRegistry and the format-neutral
// load_imu_dataset() free function.

#include "mscal/adapters/common/imu_adapter_registry.hpp"

#include <cctype>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

#include "mscal/adapters/common/imu_dataset_reader.hpp"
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

void ImuAdapterRegistry::register_adapter(Entry entry) {
  entry.name = to_lower(entry.name);
  for (auto it = entries_.begin(); it != entries_.end(); ++it) {
    if (it->name == entry.name) {
      *it = std::move(entry);
      return;
    }
  }
  entries_.push_back(std::move(entry));
}

std::vector<std::string> ImuAdapterRegistry::supported_formats() const {
  std::vector<std::string> out;
  out.reserve(entries_.size() + 1);
  out.emplace_back("auto");
  for (const auto& e : entries_) out.push_back(e.name);
  return out;
}

bool ImuAdapterRegistry::has_adapter(
    const std::string& name) const noexcept {
  const std::string lc = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == lc) return true;
  }
  return false;
}

::mscal::Expected<std::unique_ptr<IImuDatasetReader>>
ImuAdapterRegistry::create_reader(
    const ImuDataSourceConfig& config) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  const std::string requested = to_lower(config.requested_format.empty()
                                             ? std::string{"auto"}
                                             : config.requested_format);

  // Auto-detect path: iterate entries in registration order and pick
  // the first whose sniff() accepts the input path.
  if (requested == "auto") {
    if (entries_.empty()) {
      return Status::fail(ErrorCode::InvalidArgument,
          "no IMU adapters registered; cannot resolve --imu-format=auto");
    }
    for (const auto& e : entries_) {
      if (e.sniff && e.sniff(config.input_path)) {
        return e.factory();
      }
    }
    std::string msg = "could not auto-detect IMU format for '" +
                      config.input_path.string() +
                      "'. Supported formats: " +
                      format_supported_list(supported_formats()) +
                      ". Pass --imu-format explicitly.";
    return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
  }

  // Named-format path: look up the adapter by name.
  for (const auto& e : entries_) {
    if (e.name == requested) return e.factory();
  }

  std::string msg = "unsupported --imu-format '" + config.requested_format +
                    "'. Supported formats: " +
                    format_supported_list(supported_formats()) + ".";
  return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
}

// ---------------------------------------------------------------------------
// load_imu_dataset() — declared in imu_dataset_reader.hpp.
// ---------------------------------------------------------------------------

::mscal::Expected<ImuDatasetLoad> load_imu_dataset(
    const ImuAdapterRegistry&  registry,
    const ImuDataSourceConfig& config) {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  // Existence check is centralised here so every adapter returns the
  // same DatasetError code for a missing input, regardless of format.
  std::error_code ec;
  if (!config.input_path.empty()) {
    const bool exists = std::filesystem::exists(config.input_path, ec);
    if (ec) {
      return Status::fail(ErrorCode::IoError,
          "cannot stat IMU input '" + config.input_path.string() +
          "': " + ec.message());
    }
    if (!exists) {
      return Status::fail(ErrorCode::DatasetError,
          "IMU input not found: " + config.input_path.string());
    }
  }

  auto reader = registry.create_reader(config);
  if (!reader.ok()) return reader.error();
  return reader.value()->read(config);
}

}  // namespace mscal::adapters::common

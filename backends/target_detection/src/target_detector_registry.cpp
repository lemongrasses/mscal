#include "mscal/backend/target_detection/target_detector_registry.hpp"

#include <cctype>
#include <memory>
#include <string>
#include <utility>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal::backend::target_detection {
namespace {

std::string to_lower(std::string s) {
  for (auto& c : s) {
    c = static_cast<char>(
        std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

std::string format_supported_list(
    const std::vector<std::string>& names) {
  std::string out;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i) out += ", ";
    out += names[i];
  }
  return out;
}

}  // namespace

void TargetDetectorRegistry::register_detector(Entry entry) {
  entry.name = to_lower(entry.name);
  for (auto it = entries_.begin(); it != entries_.end(); ++it) {
    if (it->name == entry.name) {
      *it = std::move(entry);
      return;
    }
  }
  entries_.push_back(std::move(entry));
}

std::vector<std::string> TargetDetectorRegistry::supported_detectors() const {
  std::vector<std::string> out;
  out.reserve(entries_.size());
  for (const auto& e : entries_) out.push_back(e.name);
  return out;
}

bool TargetDetectorRegistry::has_detector(
    const std::string& name) const noexcept {
  const std::string lc = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == lc) return true;
  }
  return false;
}

::mscal::Expected<std::unique_ptr<ITargetDetector>>
TargetDetectorRegistry::resolve_detector(const std::string& name) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  const std::string requested = to_lower(name);
  for (const auto& e : entries_) {
    if (e.name == requested) return e.factory();
  }

  std::string msg = "unsupported target detector '" + name +
                    "'. Supported detectors: " +
                    format_supported_list(supported_detectors()) + ".";
  return Status::fail(ErrorCode::InvalidArgument, std::move(msg));
}

::mscal::Expected<std::unique_ptr<ITargetDetector>>
TargetDetectorRegistry::resolve_for_target(TargetType target_type) const {
  using ::mscal::ErrorCode;
  using ::mscal::Status;

  for (const auto& e : entries_) {
    if (e.supports && e.supports(target_type)) return e.factory();
  }

  std::string msg = "no target detector registered for target type '" +
                    std::string{target_type_name(target_type)} +
                    "'. Registered detectors: " +
                    format_supported_list(supported_detectors()) + ".";
  return Status::fail(ErrorCode::TargetDetectorUnavailable, std::move(msg));
}

}  // namespace mscal::backend::target_detection

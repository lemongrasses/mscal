// CameraAdapterMetadata — format-neutral provenance for a loaded camera dataset.

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mscal::adapters::common {

struct CameraAdapterMetadata {
  std::string adapter_name;
  std::string detected_format;
  std::string input_path;

  // Populated when the adapter knows how many frames it indexed.
  std::optional<std::int64_t> frame_count;

  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
};

}  // namespace mscal::adapters::common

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

  // Timestamp provenance (M3c image_folder sidecar).
  std::optional<std::string> timestamp_source;
  std::optional<std::string> timestamp_file;
  std::optional<std::string> timestamp_unit_inferred;

  std::vector<std::string> warnings;
  std::vector<std::string> rejection_reasons;
};

}  // namespace mscal::adapters::common

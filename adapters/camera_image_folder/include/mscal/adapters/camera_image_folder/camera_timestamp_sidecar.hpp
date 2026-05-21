// camera_timestamp_sidecar.hpp — parse image_folder timestamp sidecar CSV (M3c).

#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "mscal/core/expected.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal::adapters::camera_image_folder {

struct CameraTimestampSidecarTable {
  // Keys: normalized basename and/or path relative to the image directory.
  std::unordered_map<std::string, ::mscal::Timestamp> timestamps_ns;

  // One entry per sidecar data row (for orphan-row counting).
  std::unordered_set<std::string> sidecar_row_keys;

  std::string timestamp_unit_inferred;
  std::size_t ignored_orphan_rows{0};
  bool        unit_inferred_from_values{false};
};

// Load and validate a sidecar CSV. On success the table can be queried via
// lookup_timestamp_in_sidecar().
::mscal::Expected<CameraTimestampSidecarTable> load_camera_timestamp_sidecar(
    const std::filesystem::path& sidecar_path);

// Match an indexed image path against sidecar keys (basename, then relative).
bool lookup_timestamp_in_sidecar(
    const CameraTimestampSidecarTable& table,
    const std::filesystem::path&       image_path,
    const std::filesystem::path&       image_dir,
    ::mscal::Timestamp&                out);

}  // namespace mscal::adapters::camera_image_folder

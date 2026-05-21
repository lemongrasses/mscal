// CameraDataSourceConfig — adapter-neutral request for loading a camera dataset.
//
// Format-specific options (ROS topic selectors, image glob patterns, etc.)
// must NOT appear here. Concrete adapters may read sidecar configuration;
// this struct only carries fields the registry needs to dispatch.
//
// Public dependencies: standard library only.

#pragma once

#include <filesystem>
#include <optional>
#include <string>

namespace mscal::adapters::common {

struct CameraDataSourceConfig {
  // Entry point on disk (image directory, video file, rosbag path, …).
  std::filesystem::path input_path;

  // User-supplied camera id (SensorId::id()). Adapters must not invent ids.
  std::string sensor_id{"cam0"};

  // Format hint: "auto" or a registered adapter name (e.g. "image_folder").
  std::string requested_format{"auto"};

  // Optional hint for where frame timestamps come from (e.g. "filename",
  // "sidecar_csv", "exif"). Concrete adapters interpret this in M3b+.
  std::optional<std::string> timestamp_source;

  // Optional path to a timestamp sidecar file. Unused until an adapter
  // consumes it.
  std::optional<std::filesystem::path> timestamp_file;
};

}  // namespace mscal::adapters::common

// ICameraDatasetReader — minimal camera dataset adapter interface.
//
// Concrete adapters (image_folder, video, rosbag, …) implement read() and
// sniff(). load_camera_dataset() is the registry-facing entry point.

#pragma once

#include <filesystem>
#include <memory>
#include <string>

#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::common {

class CameraAdapterRegistry;

class ICameraDatasetReader {
 public:
  virtual ~ICameraDatasetReader() = default;

  virtual ::mscal::Expected<CameraDataset> read(
      const CameraDataSourceConfig& config) = 0;

  virtual bool sniff(const std::filesystem::path& input_path) const = 0;

  virtual std::string format_name() const = 0;
};

::mscal::Expected<CameraDataset> load_camera_dataset(
    const CameraAdapterRegistry&  registry,
    const CameraDataSourceConfig& config);

}  // namespace mscal::adapters::common

// CameraImageFolderReader — production image_folder camera adapter (M3b).
//
// Scans a single directory (non-recursive) for image files and returns a
// CameraDataset of ImageRef locators. No pixel decoding; no OpenCV.
//
// Registration: register_camera_image_folder_adapter(registry). The CLI
// does not register this adapter until a later wave wires --images.

#pragma once

#include <filesystem>

#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::camera_image_folder {

// Returns true when path is an existing directory containing at least one
// supported image file (case-insensitive extension match, non-recursive).
bool sniff_camera_image_folder(const std::filesystem::path& input_path);

class CameraImageFolderReader : public common::ICameraDatasetReader {
 public:
  std::string format_name() const override;

  bool sniff(const std::filesystem::path& input_path) const override;

  ::mscal::Expected<common::CameraDataset> read(
      const common::CameraDataSourceConfig& config) override;
};

void register_camera_image_folder_adapter(
    common::CameraAdapterRegistry& registry);

}  // namespace mscal::adapters::camera_image_folder

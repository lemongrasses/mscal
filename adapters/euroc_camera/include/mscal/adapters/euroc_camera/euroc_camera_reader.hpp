// EuRoC MAV camera directory adapter (M5ak).
//
// Input: <sequence>/mav0/cam0 or cam1 with data.csv + data/*.png.
// Registration: register_euroc_camera_adapter(registry) — register before
// image_folder so --image-format auto resolves EuRoC layout first.

#pragma once

#include <filesystem>

#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/expected.hpp"

namespace mscal::adapters::euroc_camera {

bool sniff_euroc_camera(const std::filesystem::path& input_path);

class EurocCameraReader : public common::ICameraDatasetReader {
 public:
  std::string format_name() const override;

  bool sniff(const std::filesystem::path& input_path) const override;

  ::mscal::Expected<common::CameraDataset> read(
      const common::CameraDataSourceConfig& config) override;
};

void register_euroc_camera_adapter(common::CameraAdapterRegistry& registry);

}  // namespace mscal::adapters::euroc_camera

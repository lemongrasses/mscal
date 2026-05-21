// CameraDataset — canonical camera frames plus adapter provenance.
//
// Frames hold ImageRef locators (no pixel buffers). Target detection and
// calibration consume this type after adapters materialize it.

#pragma once

#include <vector>

#include "mscal/adapters/common/camera_adapter_metadata.hpp"
#include "mscal/sensors/camera_frame.hpp"
#include "mscal/sensors/sensor_id.hpp"

namespace mscal::adapters::common {

struct CameraDataset {
  ::mscal::SensorId                    sensor_id{::mscal::SensorKind::Camera, ""};
  std::vector<::mscal::CameraFrame>    frames;
  CameraAdapterMetadata                metadata;

  bool empty() const noexcept { return frames.empty(); }
};

}  // namespace mscal::adapters::common

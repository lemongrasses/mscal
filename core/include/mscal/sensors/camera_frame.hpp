// CameraFrame — a single camera observation: which camera, when, and where
// to find the image bytes.
//
// CameraFrame deliberately holds an ImageRef (a *locator*), not an
// ImageBuffer. Pipelines either load the buffer on demand or pass an
// ImageView when an image is already in memory.

#pragma once

#include <string>

#include "mscal/sensors/image_ref.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal {

struct ImageMetadata {
  std::string camera_make;
  std::string camera_model;
  double      exposure_s{0.0};
  int         iso{0};
  std::string notes;
};

struct CameraFrame {
  SensorId      camera_id{SensorKind::Camera, ""};
  Timestamp     t{};
  ImageRef      image{};
  ImageMetadata metadata{};
};

}  // namespace mscal

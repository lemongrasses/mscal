#pragma once

// Parsers for externally produced calibration files (internal to the engine).
//   kitti_cam_to_cam   KITTI raw calib_cam_to_cam.txt; kind camera_intrinsics, selector "00".."03"
//   kitti_velo_to_cam  KITTI raw calib_velo_to_cam.txt; kind lidar_camera (camera 00, Velodyne)
//   kalibr_camchain    Kalibr camchain(-imucam).yaml; kind camera_intrinsics or camera_imu,
//                      selector = camera name (default "cam0")

#include <filesystem>
#include <string>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine::detail {

struct ParsedParameters {
  model::Json values;  // Run-result format of the kind
  model::Json frames;  // coordinate frames / conventions, in words
  std::string selector;
};

Result<ParsedParameters> parse_parameter_file(const std::string& format, const std::filesystem::path& file,
                                              const std::string& kind, const std::string& selector);

}  // namespace mscal::engine::detail

#pragma once

// Parsers for externally produced calibration files (internal to the engine). Every format reads into
// the Run-result format of its kind (the same values mscal's own runs produce), so imported values and
// mscal results are interchangeable; `frames` records the conventions of the file in words.
//
//   format             kinds                         file
//   mscal_json         any                           calibration.json exported by mscal (lossless)
//   kalibr_camchain    camera_intrinsics, camera_imu camchain(-imucam).yaml; selector = camera ("cam0")
//   kalibr_imu         imu_noise                     Kalibr imu.yaml (top level, or selector "imu0")
//   opencv_yaml        camera_intrinsics             cv::FileStorage camera file (K/D or camera_matrix/
//                                                    distortion_coefficients, image_width/height)
//   ros_camera_info    camera_intrinsics             ROS camera_calibration / camera_info YAML (ost.yaml)
//   kitti_cam_to_cam   camera_intrinsics             KITTI raw calib_cam_to_cam.txt; selector "00".."03"
//   kitti_velo_to_cam  lidar_camera                  KITTI raw calib_velo_to_cam.txt (p_cam = R p_velo + T)
//   kitti_imu_to_velo  lidar_imu                     KITTI raw calib_imu_to_velo.txt (p_velo = R p_imu + T)
//   dso_camera         camera_intrinsics             DSO camera.txt (RadTan / EquiDistant / Pinhole; relative form
//                                                    converted as DSO does)
//   ros_tf_static      camera_imu, lidar_camera,     static transforms of a bag (mscal.tf_static/1, written by
//                      lidar_imu                     scripts/convert/rosbag_params.py); selector
//                                                    "camera=<frame>,imu=<frame>"; no time offset
//   auto               (by content and kind)         one of the above
//
// Units: metres, seconds, pixels (all the formats above use them; nothing is rescaled, except DSO's relative
// form, which DSO itself defines in image sizes). Values that look like another unit (normalised intrinsics,
// millimetres, milliseconds) or are not finite are refused by algorithms::check_result_values.

#include <filesystem>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine::detail {

struct ParsedParameters {
  model::Json values;  // Run-result format of the kind
  model::Json frames;  // coordinate frames / conventions, in words
  std::string selector;
  std::string format;  // the format actually read (resolves "auto")
};

const std::vector<std::string>& parameter_formats();

Result<ParsedParameters> parse_parameter_file(const std::string& format, const std::filesystem::path& file,
                                              const std::string& kind, const std::string& selector);

}  // namespace mscal::engine::detail

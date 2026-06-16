// target_config_yaml.hpp — parse Kalibr-style target-config YAML (M5ax/M5ay).
//
// Supports AprilGrid (M5ax) and Checkerboard (M5ay). yaml-cpp is confined to
// backends/target_detection/src; this header exposes only core types.
//
// Kalibr AprilGrid YAML (as shipped with EuRoC cam_april / imu_april):
//
//   target_type: 'aprilgrid'   # gridtype
//   tagCols: 6                  # number of apriltags
//   tagRows: 6                  # number of apriltags
//   tagSize: 0.088              # edge length of one tag [m]
//   tagSpacing: 0.3             # ratio of inter-tag gap to tagSize
//
// AprilGrid field mapping:
//   tagRows    -> AprilGridConfig::tag_rows
//   tagCols    -> AprilGridConfig::tag_cols
//   tagSize    -> AprilGridConfig::tag_size_m
//   tagSpacing -> AprilGridConfig::tag_spacing
//   tagFamily  -> AprilGridConfig::tag_family   (optional; default tag36h11)
//
// Kalibr Checkerboard YAML:
//
//   target_type: 'checkerboard'
//   targetRows: 7               # inner corner rows   (alias: target_rows)
//   targetCols: 10              # inner corners/row   (alias: target_cols)
//   rowSpacingMeters: 0.04      # square size [m]     (alias: colSpacingMeters;
//                               #   must be equal — non-square not supported)
//
// Checkerboard field mapping:
//   targetRows / target_rows       -> CheckerboardConfig::rows
//   targetCols / target_cols       -> CheckerboardConfig::cols
//   squareSizeMeters / squareSize / square_size_meters / square_size
//     or rowSpacingMeters == colSpacingMeters  -> CheckerboardConfig::square_size_m

#pragma once

#include <string>

#include "mscal/core/expected.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::target_detection {

// Default AprilGrid tag family when the YAML omits one.
inline constexpr const char* kDefaultAprilGridFamily = "tag36h11";

// Parses a Kalibr-style target-config YAML file and returns the corresponding
// TargetConfig (AprilGridConfig or CheckerboardConfig).
//
// Errors:
//   - IoError      : file missing / unreadable.
//   - ParseError   : invalid YAML, non-mapping root, missing/non-scalar field.
//   - TargetConfigInvalid / TargetTypeUnsupported : semantic validation.
//
// The returned AprilGridConfig keeps the default min_detected_tags; callers set
// their own per-use threshold (the debug CLI uses 1).
Expected<TargetConfig> load_target_config_from_file(const std::string& path);

}  // namespace mscal::backend::target_detection

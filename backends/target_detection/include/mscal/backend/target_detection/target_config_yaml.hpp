// target_config_yaml.hpp — parse Kalibr-style target-config YAML (M5ax).
//
// v1 supports AprilGrid only. The parser maps the Kalibr AprilGrid fields onto
// AprilGridConfig so callers can avoid manual --aprilgrid-* flags. yaml-cpp is
// confined to backends/target_detection/src; this header exposes only core
// types.
//
// Kalibr AprilGrid YAML (as shipped with EuRoC cam_april / imu_april):
//
//   target_type: 'aprilgrid'   # gridtype
//   tagCols: 6                  # number of apriltags
//   tagRows: 6                  # number of apriltags
//   tagSize: 0.088              # edge length of one tag [m]
//   tagSpacing: 0.3             # ratio of inter-tag gap to tagSize
//
// Field mapping:
//   tagRows    -> AprilGridConfig::tag_rows
//   tagCols    -> AprilGridConfig::tag_cols
//   tagSize    -> AprilGridConfig::tag_size_m
//   tagSpacing -> AprilGridConfig::tag_spacing
//   tagFamily  -> AprilGridConfig::tag_family   (optional; default tag36h11)
//
// Checkerboard target-config parsing is intentionally out of scope for this
// wave; an unsupported target_type is rejected with a clear error.

#pragma once

#include <string>

#include "mscal/core/expected.hpp"
#include "mscal/targets/target_config.hpp"

namespace mscal::backend::target_detection {

// Default AprilGrid tag family when the YAML omits one.
inline constexpr const char* kDefaultAprilGridFamily = "tag36h11";

// Parses a Kalibr-style target-config YAML file and returns the corresponding
// TargetConfig. v1 only resolves target_type 'aprilgrid' (an AprilGridConfig).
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

// TargetType — closed set of calibration targets supported by mscal.
//
// Adding a new entry is a breaking change for existing TargetConfig
// switches; do it via an ADR.

#pragma once

#include <string_view>

namespace mscal {

enum class TargetType {
  Checkerboard,
  AprilGrid,
  ArucoGrid,
  Charuco,
  CircleGrid,
  AsymmetricCircleGrid,
  Custom,
};

constexpr std::string_view target_type_name(TargetType t) noexcept {
  switch (t) {
    case TargetType::Checkerboard:         return "checkerboard";
    case TargetType::AprilGrid:            return "aprilgrid";
    case TargetType::ArucoGrid:            return "aruco_grid";
    case TargetType::Charuco:              return "charuco";
    case TargetType::CircleGrid:           return "circle_grid";
    case TargetType::AsymmetricCircleGrid: return "asymmetric_circle_grid";
    case TargetType::Custom:               return "custom";
  }
  return "unknown";
}

}  // namespace mscal

// TargetConfig — variant over the per-type configuration structs. Each
// concrete config carries enough information for the corresponding detector
// to materialize target_point_ids and object_points_target.
//
// Configs include a validate() method that returns a Status describing the
// first problem found (or Ok). validate() lives in core (no third-party
// deps), so CLI/GUI can sanity-check input before invoking a backend.

#pragma once

#include <string>
#include <variant>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"
#include "mscal/targets/target_type.hpp"

namespace mscal {

struct CheckerboardConfig {
  int    rows           = 0;
  int    cols           = 0;
  double square_size_m  = 0.0;

  Status validate() const {
    if (rows < 2 || cols < 2) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "checkerboard rows and cols must each be >= 2");
    }
    if (square_size_m <= 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "checkerboard square_size_m must be > 0");
    }
    return {};
  }
};

struct AprilGridConfig {
  std::string tag_family        = "tag36h11";
  int         tag_rows          = 0;
  int         tag_cols          = 0;
  double      tag_size_m        = 0.0;
  double      tag_spacing       = 0.0;
  int         min_detected_tags = 4;

  Status validate() const {
    if (tag_rows < 1 || tag_cols < 1) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid tag_rows and tag_cols must each be >= 1");
    }
    if (tag_size_m <= 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid tag_size_m must be > 0");
    }
    if (tag_spacing < 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid tag_spacing must be >= 0");
    }
    if (min_detected_tags < 1) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid min_detected_tags must be >= 1");
    }
    if (tag_family.empty()) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aprilgrid tag_family must be set (e.g. tag36h11)");
    }
    return {};
  }
};

struct ArucoGridConfig {
  std::string dictionary             = "DICT_5X5_100";
  int         rows                   = 0;
  int         cols                   = 0;
  double      marker_length_m        = 0.0;
  double      marker_separation_m    = 0.0;

  Status validate() const {
    if (rows < 1 || cols < 1) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aruco_grid rows and cols must each be >= 1");
    }
    if (marker_length_m <= 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aruco_grid marker_length_m must be > 0");
    }
    if (marker_separation_m < 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "aruco_grid marker_separation_m must be >= 0");
    }
    return {};
  }
};

struct CharucoConfig {
  int         squares_x       = 0;
  int         squares_y       = 0;
  double      square_length_m = 0.0;
  double      marker_length_m = 0.0;
  std::string dictionary      = "DICT_6X6_250";

  Status validate() const {
    if (squares_x < 2 || squares_y < 2) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "charuco squares_x and squares_y must each be >= 2");
    }
    if (square_length_m <= 0.0) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "charuco square_length_m must be > 0");
    }
    if (marker_length_m <= 0.0 || marker_length_m >= square_length_m) {
      return Status::fail(ErrorCode::TargetConfigInvalid,
                          "charuco marker_length_m must be in (0, square_length_m)");
    }
    return {};
  }
};

using TargetConfig = std::variant<
    CheckerboardConfig,
    AprilGridConfig,
    ArucoGridConfig,
    CharucoConfig>;

inline TargetType target_type_of(const TargetConfig& cfg) noexcept {
  return std::visit(
      [](auto const& c) noexcept -> TargetType {
        using T = std::decay_t<decltype(c)>;
        if constexpr (std::is_same_v<T, CheckerboardConfig>) return TargetType::Checkerboard;
        else if constexpr (std::is_same_v<T, AprilGridConfig>) return TargetType::AprilGrid;
        else if constexpr (std::is_same_v<T, ArucoGridConfig>) return TargetType::ArucoGrid;
        else if constexpr (std::is_same_v<T, CharucoConfig>)   return TargetType::Charuco;
        else                                                   return TargetType::Custom;
      },
      cfg);
}

inline Status validate(const TargetConfig& cfg) {
  return std::visit([](auto const& c) { return c.validate(); }, cfg);
}

}  // namespace mscal

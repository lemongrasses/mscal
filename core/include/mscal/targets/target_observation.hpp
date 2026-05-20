// TargetObservation / TargetObservationBatch — canonical detection output.
//
// Detectors produce one TargetObservation per CameraFrame (or none if
// detection failed). The fields target_point_ids, image_points_px, and
// object_points_target are parallel vectors of the same length. For
// AprilGrid / ArUco / ChArUco the ids are the canonical tag corner ids;
// for checkerboards the ids are the inner-corner index in row-major order.

#pragma once

#include <cstdint>
#include <vector>

#include "mscal/geometry/vec.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/targets/target_type.hpp"
#include "mscal/time/timestamp.hpp"

namespace mscal {

struct DetectionQuality {
  double  mean_corner_response{0.0};
  double  spatial_spread{0.0};        // RMS distance from centroid, px
  int     accepted_point_count{0};
  int     rejected_point_count{0};
  bool    is_full_grid{false};
  std::string notes;
};

struct TargetObservation {
  SensorId           camera_id{SensorKind::Camera, ""};
  Timestamp          t{};
  TargetType         target_type{TargetType::Custom};
  std::vector<int>   target_point_ids;
  std::vector<Vec2>  image_points_px;
  std::vector<Vec3>  object_points_target;
  DetectionQuality   quality{};

  bool empty() const noexcept { return image_points_px.empty(); }

  std::size_t point_count() const noexcept { return image_points_px.size(); }

  // Internal consistency check: parallel vectors must agree in size.
  bool is_consistent() const noexcept {
    const auto n = image_points_px.size();
    return target_point_ids.size() == n && object_points_target.size() == n;
  }
};

struct TargetObservationBatch {
  SensorId                       camera_id{SensorKind::Camera, ""};
  TargetType                     target_type{TargetType::Custom};
  std::vector<TargetObservation> observations;

  std::size_t frame_count() const noexcept { return observations.size(); }
  std::size_t total_points() const noexcept {
    std::size_t n = 0;
    for (auto const& o : observations) n += o.point_count();
    return n;
  }
};

}  // namespace mscal

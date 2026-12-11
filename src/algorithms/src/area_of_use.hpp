#pragma once

// Area of use of a camera's intrinsics (benchmark_plan.md addenda 3 and 5): shared by the algorithms that bind
// camera_intrinsics and solve target poses with them (camera_imu_rotation, camera_imu, lidar_camera.target_planes).
// Corners farther than the applied radius from the principal point are left out before a pose is solved; the
// validators' Required check passes only for a validated area.

#include <functional>
#include <string>
#include <vector>

#include "mscal/algorithms/algorithm.hpp"

namespace mscal::algorithms::area {

struct AreaOfUse {
  // "validated": from the intrinsics' acceptance validation; "validated, narrowed by the task": that,
  // reduced by the declared radius; "declared": only the declared radius (never validated); "none".
  std::string source = "none";
  double radius_px = 0;  // 0 with source "none"
  double cx = 0, cy = 0;
};
// The area applied to a run from its intrinsics binding, the bound principal point and the declared radius
// (setting intrinsics_area_px, 0 = none).
AreaOfUse area_of_use(const model::InputBinding& intrinsics, double cx, double cy, double declared_px);
// Diagnostics key the algorithms write and the validators read. Its object holds source, radius_px,
// principal_point, corners_detected / used / excluded, max_corner_radius_used_px, views_detected / excluded /
// posed, views_posed_without_area and "unit" (what a view is: "views" for camera frames, "boards" for
// LiDAR-camera boards).
constexpr const char* kAreaKey = "intrinsics_area_of_use";
// " (the intrinsics' area of use left out N of M posed views)" when it did, else empty: appended to messages
// of runs that fail a minimum after the exclusion.
std::string area_note(const Json& diagnostics);
// The two area checks (Required intrinsics_area_of_use, Advisory area_views_retained) of a validator.
void push_area_checks(const AlgorithmInfo& info, const model::Run& run, const Json& thresholds,
                      const std::function<bool(const CheckSpec&)>& enabled, std::vector<model::CheckResult>& out);
// Their specs, appended to each algorithm's check list.
std::vector<CheckSpec> area_check_specs();
// The intrinsics_area_px setting spec.
SettingSpec area_setting_spec();

}  // namespace mscal::algorithms::area

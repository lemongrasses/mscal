// TargetType, TargetConfig validation, TargetObservation.

#include "check_macros.hpp"

#include "mscal/targets/target_config.hpp"
#include "mscal/targets/target_observation.hpp"
#include "mscal/targets/target_type.hpp"

#include <string_view>

using namespace mscal;

int main() {
  // target_type_name covers all variants we use.
  MSCAL_CHECK(target_type_name(TargetType::Checkerboard) == std::string_view{"checkerboard"});
  MSCAL_CHECK(target_type_name(TargetType::AprilGrid)    == std::string_view{"aprilgrid"});
  MSCAL_CHECK(target_type_name(TargetType::ArucoGrid)    == std::string_view{"aruco_grid"});
  MSCAL_CHECK(target_type_name(TargetType::Charuco)      == std::string_view{"charuco"});

  // Checkerboard validation.
  {
    CheckerboardConfig good{7, 10, 0.04};
    MSCAL_CHECK(good.validate().ok());

    CheckerboardConfig bad_rows{1, 10, 0.04};
    MSCAL_CHECK(!bad_rows.validate().ok());
    MSCAL_CHECK_EQ(bad_rows.validate().code(), ErrorCode::TargetConfigInvalid);

    CheckerboardConfig bad_size{7, 10, 0.0};
    MSCAL_CHECK(!bad_size.validate().ok());
  }

  // AprilGrid validation.
  {
    AprilGridConfig good;
    good.tag_rows = 6; good.tag_cols = 6;
    good.tag_size_m = 0.066; good.tag_spacing = 0.303;
    good.min_detected_tags = 8;
    MSCAL_CHECK(good.validate().ok());

    AprilGridConfig bad_family = good;
    bad_family.tag_family = "";
    MSCAL_CHECK(!bad_family.validate().ok());

    AprilGridConfig bad_min = good;
    bad_min.min_detected_tags = 0;
    MSCAL_CHECK(!bad_min.validate().ok());
  }

  // ArucoGrid validation.
  {
    ArucoGridConfig c{"DICT_5X5_100", 4, 5, 0.05, 0.01};
    MSCAL_CHECK(c.validate().ok());
    c.marker_length_m = 0.0;
    MSCAL_CHECK(!c.validate().ok());
  }

  // Charuco validation: marker_length_m must be in (0, square_length_m).
  {
    CharucoConfig c;
    c.squares_x = 7; c.squares_y = 10;
    c.square_length_m = 0.04; c.marker_length_m = 0.03;
    MSCAL_CHECK(c.validate().ok());

    c.marker_length_m = 0.04;        // equal -> invalid
    MSCAL_CHECK(!c.validate().ok());
    c.marker_length_m = 0.05;        // exceeds square -> invalid
    MSCAL_CHECK(!c.validate().ok());
  }

  // target_type_of dispatch on the variant.
  TargetConfig v{AprilGridConfig{}};
  MSCAL_CHECK_EQ(target_type_of(v), TargetType::AprilGrid);
  v = CheckerboardConfig{7, 10, 0.04};
  MSCAL_CHECK_EQ(target_type_of(v), TargetType::Checkerboard);

  // validate() free function dispatches per variant.
  MSCAL_CHECK(validate(v).ok());
  v = CheckerboardConfig{1, 10, 0.04};
  MSCAL_CHECK(!validate(v).ok());

  // TargetObservation consistency check.
  TargetObservation obs;
  obs.target_type = TargetType::AprilGrid;
  obs.target_point_ids = {0, 1, 2};
  obs.image_points_px = {Vec2{1, 1}, Vec2{2, 2}, Vec2{3, 3}};
  obs.object_points_target = {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}};
  MSCAL_CHECK(obs.is_consistent());
  MSCAL_CHECK_EQ(obs.point_count(), static_cast<std::size_t>(3));

  obs.image_points_px.pop_back();
  MSCAL_CHECK(!obs.is_consistent());

  // Empty TargetObservation.
  TargetObservation empty;
  MSCAL_CHECK(empty.empty());
  MSCAL_CHECK(empty.is_consistent());

  // TargetObservationBatch aggregates points across observations.
  TargetObservationBatch batch;
  TargetObservation a; a.image_points_px.assign(5, Vec2::Zero());
  a.target_point_ids.assign(5, 0); a.object_points_target.assign(5, Vec3::Zero());
  TargetObservation b; b.image_points_px.assign(7, Vec2::Zero());
  b.target_point_ids.assign(7, 0); b.object_points_target.assign(7, Vec3::Zero());
  batch.observations = {a, b};
  MSCAL_CHECK_EQ(batch.frame_count(),  static_cast<std::size_t>(2));
  MSCAL_CHECK_EQ(batch.total_points(), static_cast<std::size_t>(12));

  MSCAL_TEST_REPORT("targets");
}
